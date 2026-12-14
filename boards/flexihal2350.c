/*
  flexihal2350.c - init code for flexihal2350

  Part of grblHAL

  Copyright (c) 2021-2025 Terje Io
  Copyright (c) 2025 Expatria Technologies Inc.
  Copyright (c) 2026 Mitchell Grams
  
  grblHAL is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.

  grblHAL is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
  GNU General Public License for more details.

  You should have received a copy of the GNU General Public License
  along with grblHAL. If not, see <http://www.gnu.org/licenses/>.
*/

#include "driver.h"

#if defined(BOARD_FLEXIHAL2350)

#include "grbl/hal.h"
#include "grbl/task.h"
#include "grbl/state_machine.h"
#include "grbl/pin_bits_masks.h"

#include "hardware/i2c.h"

// FlexGPIO plugin API
extern bool flexgpio_read_inputs (void);

// I2C clock used while the FlexGPIO firmware is transferred into the expander RAM.
#ifndef FLEXIHAL_FW_LOAD_I2C_CLOCK
#define FLEXIHAL_FW_LOAD_I2C_CLOCK 1000000UL
#endif

// Delay before the confirming I2C read of a motor fault, acts as a debounce.
#ifndef FLEXIHAL_FAULT_CONFIRM_MS
#define FLEXIHAL_FAULT_CONFIRM_MS 10
#endif

static control_signals_get_state_ptr hal_control_get_state;

typedef struct {
    uint8_t n_pins;
    struct {
        uint8_t axis;
        uint8_t port;
        xbar_t  pin;
    } motor[N_ABC_MOTORS + 3];
} motor_pins_t;

static motor_pins_t fault_signals = {};
static bool fault_confirm_pending = false;

bool input_add_expander_pin (xbar_t *input)
{
    bool ok;

    if((ok = xbar_is_motor_fault_in(input->function))) {
        fault_signals.motor[fault_signals.n_pins].pin = (xbar_t)*input;
        fault_signals.motor[fault_signals.n_pins].port = IOPORT_UNASSIGNED;
        fault_signals.motor[fault_signals.n_pins++].axis = xbar_fault_pin_to_axis(input->function);
    }

    return ok;
}

//*************************  FLEXGPIO FIRMWARE LOAD  *************************//

// Called by the FlexGPIO plugin around the firmware transfer, no other I2C traffic (EEPROM) takes place meanwhile.
// The plugin retries the transfer at the normal clock if it fails at the fast clock.
void flexgpio_i2c_fast_mode (bool fast)
{
    i2c_set_baudrate(I2C_PORT == 0 ? i2c0 : i2c1, fast ? FLEXIHAL_FW_LOAD_I2C_CLOCK : I2C_CLOCK);
}

//*************************  MOTOR FAULTS  *************************//

// Fault state computed from the cached expander input states, memory reads only (no I2C).
// Safe to call from interrupt context.
static stepper_state_t get_motor_faults (void)
{
    stepper_state_t fault = {0};

    if(settings.motor_fault_enable.mask) {

        uint_fast8_t idx;
        xbar_t *pin;

        for(idx = 0; idx < fault_signals.n_pins; idx++) {
            if(bit_istrue(settings.motor_fault_enable.mask, bit(fault_signals.motor[idx].axis))) {

                pin = &fault_signals.motor[idx].pin;

                if((pin->get_value(pin) != 0.0f) ^ bit_istrue(settings.motor_fault_invert.mask, bit(fault_signals.motor[idx].axis)))
                    xbar_stepper_state_set(&fault, fault_signals.motor[idx].axis, pin->function >= Input_MotorFaultX2);
            }
        }
    }

    return fault;
}

// Runs FLEXIHAL_FAULT_CONFIRM_MS after a fault input changed: re-reads the expander inputs over I2C
// and raises the motor fault only if it is still active.
static void confirm_motor_fault (void *data)
{
    if(flexgpio_read_inputs() && get_motor_faults().state && !(state_get() & (STATE_ALARM|STATE_ESTOP))) {
        control_signals_t signals = hal_control_get_state();
        signals.motor_fault = On;
        hal.control.interrupt_callback(signals);
    }

    fault_confirm_pending = false;
}

// Called in foreground context by the FlexGPIO plugin when a motor fault input changes state.
static void onMotorFaultChanged (uint8_t port, bool state)
{
    if(!fault_confirm_pending && settings.motor_fault_enable.mask)
        fault_confirm_pending = task_add_delayed(confirm_motor_fault, NULL, FLEXIHAL_FAULT_CONFIRM_MS);
}

// Find the aux port numbers that the core assigned to the claimed fault inputs.
// ioports_enumerate() is not used here since it does not resolve the port number of claimed external
// ports correctly (it maps the pin id instead of the port number), so all port numbers are scanned.
static void find_fault_ports (void)
{
    xbar_t *info;
    uint_fast8_t idx, port = N_AUX_DIN_MAX;

    do {
        if((info = hal.port.get_pin_info(Port_Digital, Port_Input, --port)) && info->cap.external && xbar_is_motor_fault_in(info->function)) {
            for(idx = 0; idx < fault_signals.n_pins; idx++) {
                if(fault_signals.motor[idx].pin.pin == info->pin)
                    fault_signals.motor[idx].port = port;
            }
        }
    } while(port);
}

static stepper_status_t getDriverStatus (bool reset)
{
    stepper_status_t status = {};

    status.fault = get_motor_faults();

    return status;
}

static control_signals_t getControlState (void)
{
    control_signals_t state = hal_control_get_state();

    state.motor_fault = get_motor_faults().state != 0;

    return state;
}

static void motor_faults_init (void)
{
    uint_fast8_t idx;

    // The fault interrupts and handlers are always installed when the board has fault inputs, $744 and $745
    // are checked when a fault is evaluated so that changes take effect without a reboot.
    if((hal.signals_cap.motor_fault = fault_signals.n_pins != 0)) {

        find_fault_ports();

        for(idx = 0; idx < fault_signals.n_pins; idx++) {
            if(fault_signals.motor[idx].port == IOPORT_UNASSIGNED ||
                !ioport_enable_irq(fault_signals.motor[idx].port, IRQ_Mode_Change, onMotorFaultChanged))
                task_run_on_startup(report_warning, "FlexiHAL2350: failed to enable motor fault interrupt!");
        }

        hal.stepper.status = getDriverStatus;

        hal_control_get_state = hal.control.get_state;
        hal.control.get_state = getControlState;
    }
}

//*************************  PROBE / TOOLSETTER  *************************//

// The probe and the toolsetter inputs are on the expander. The expander drives a single
// hardware probe line (PROBE_PIN) with the raw level of the input selected by the probe mask.
// Inversion is handled by the core, per probe, as for native probe inputs.

#if PROBE_ENABLE

static probe_configure_ptr probe_configure;

static aux_ctrl_t probe_pin = { .function = Input_Probe, .port = IOPORT_UNASSIGNED, .gpio.pin = 4 };
#if FLEXIHAL_TOOLSETTER
static aux_ctrl_t toolsetter_pin = { .function = Input_Toolsetter, .port = IOPORT_UNASSIGNED, .gpio.pin = 3 };
#endif

static bool mux_valid = false;
static probe_id_t mux_probe = Probe_Default;

static bool claim_mux_pin (aux_ctrl_t *aux)
{
    xbar_t *pin;

    if(ioports_enumerate(Port_Digital, Port_Input, (pin_cap_t){ .external = On, .claimable = On }, __find_in_ext, aux) &&
        (pin = ioport_claim(Port_Digital, Port_Input, &aux->port, "Probe multiplexer"))) {
        ioport_set_function(pin, aux->function, NULL);
        return true;
    }

    aux->port = IOPORT_UNASSIGNED;

    return false;
}

// Route the selected input to the hardware probe line. The previous input is removed from
// the probe mask first so that both are never routed at the same time.
// The plugin writes the probe mask synchronously and verifies it.
static bool set_probe_mux (probe_id_t probe_id)
{
    bool ok;

#if FLEXIHAL_TOOLSETTER
    aux_ctrl_t *on = probe_id == Probe_Toolsetter ? &toolsetter_pin : &probe_pin,
               *off = probe_id == Probe_Toolsetter ? &probe_pin : &toolsetter_pin;

    if(off->port != IOPORT_UNASSIGNED)
        ioport_enable_irq(off->port, IRQ_Mode_None, NULL);
#else
    aux_ctrl_t *on = &probe_pin;
#endif

    if((ok = on->port != IOPORT_UNASSIGNED && ioport_enable_irq(on->port, IRQ_Mode_All, NULL))) {
        mux_probe = probe_id;
        mux_valid = true;
    }

    return ok;
}

// Called by the core whenever the active probe changes (from probe select, with its IRQ disabled)
// and at the start of each probing cycle: make sure the expander routes the active probe input first.
static void probeConfigure (bool is_probe_away, bool probing)
{
    probe_id_t probe_id = hal.probe.get_state().probe_id;

    if(!mux_valid || probe_id != mux_probe)
        set_probe_mux(probe_id);

    probe_configure(is_probe_away, probing);
}

#if FLEXIHAL_TOOLSETTER

static bool toolsetterGetState (void *input)
{
    return DIGITAL_IN(PROBE_PIN);
}

static bool find_probe_port (xbar_t *properties, uint8_t port, void *data)
{
    bool ok;

    if((ok = !properties->cap.external && properties->function == Input_Probe)) {
        ((aux_ctrl_t *)data)->port = port;
        ((aux_ctrl_t *)data)->irq_mode = properties->cap.irq_mode;
    }

    return ok;
}

#endif // FLEXIHAL_TOOLSETTER

static void probe_mux_init (void)
{
    if(!claim_mux_pin(&probe_pin)) {
        task_run_on_startup(report_warning, "FlexiHAL2350: failed to claim the expander probe input!");
        return;
    }

#if FLEXIHAL_TOOLSETTER

    // Register the toolsetter as a second probe on the native probe line, the expander switches the input.
    aux_ctrl_t probe_line = { .port = IOPORT_UNASSIGNED };

    if(claim_mux_pin(&toolsetter_pin) &&
        ioports_enumerate(Port_Digital, Port_Input, (pin_cap_t){}, find_probe_port, &probe_line))
        hal.driver_cap.toolsetter = probe_add(Probe_Toolsetter, probe_line.port, probe_line.irq_mode, NULL, toolsetterGetState);

    if(!hal.driver_cap.toolsetter)
        task_run_on_startup(report_warning, "FlexiHAL2350: failed to add toolsetter!");

#endif

    if(hal.probe.configure) {
        probe_configure = hal.probe.configure;
        hal.probe.configure = probeConfigure;
    }
}

#endif // PROBE_ENABLE

static void driverSetup (void *data)
{
    motor_faults_init();

#if PROBE_ENABLE
    if(hal.probe.select)
        hal.probe.select(Probe_Default);
    if(!mux_valid)
        set_probe_mux(Probe_Default);
#endif
}

void board_init (void)
{
#if PROBE_ENABLE
    probe_mux_init();
#endif

    task_run_on_startup(driverSetup, NULL);
}

#endif // BOARD_FLEXIHAL2350
