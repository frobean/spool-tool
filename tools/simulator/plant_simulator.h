/**
 * SpoolTool - Plant Simulator
 *
 * Physics-based model of turbo boost system for controller testing
 * Models key dynamics without car/engine risk
 */

#ifndef PLANT_SIMULATOR_H
#define PLANT_SIMULATOR_H

#include <stdint.h>
#include <stdbool.h>

/**
 * Plant State (internal physics, not all observable by controller)
 */
typedef struct {
    // Pneumatic system (observable via sensors)
    float regulator_psi;        // Pneumatic supply pressure (PA1)
    float dome_top_psi;         // Wastegate top dome pressure (PA2)
    float dome_bot_psi;         // Wastegate bottom dome pressure (PA3)

    // Wastegate dynamics (HIDDEN from controller)
    float wastegate_position;   // 0.0 = fully closed, 1.0 = fully open
    float wastegate_velocity;   // Rate of change (for damping)

    // Boost/turbo dynamics (observable via MAP sensor)
    float boost_psi;            // Manifold pressure above ambient (PA0)
    float turbo_speed_rpm;      // HIDDEN: turbine shaft speed
    float exhaust_psi;          // HIDDEN: pre-turbine pressure (relative)

    // Engine/ECU dynamics (observable via UDS)
    float engine_rpm;           // Engine speed
    float desired_torque_lb_ft; // ECU requested torque (from driver input)
    float actual_torque_lb_ft;  // Engine actual torque (lags desired)

    // Disturbance inputs (simulated driver/environment)
    float throttle_position;    // 0.0-1.0 (driver input)
    float ambient_pressure_psi; // Barometric pressure (default 14.7)

    // Time tracking
    float time_sec;             // Simulation time
    float dt_sec;               // Time step
} PlantState_t;

/**
 * Plant Parameters (tunable physics constants)
 */
typedef struct {
    // Turbo spool dynamics
    float turbo_spool_tau_sec;      // Time constant for boost buildup (0.2-0.5s typical)
    float turbo_despool_tau_sec;    // Time constant for boost dump (0.1-0.2s typical)
    float max_boost_psi;            // Maximum achievable boost (wastegate closed)

    // Wastegate pneumatics
    float wastegate_tau_sec;        // Pneumatic actuation lag (0.05-0.1s typical)
    float wastegate_spring_psi;     // Spring force (5 PSI nominal)
    float wastegate_damping;        // Damping coefficient (0.5-1.0)
    float wastegate_open_span_psi;  // Smoothness of opening curve (PSI span)
    float wastegate_stiction;       // Minimum position delta to move (0-1)

    // Engine/ECU response
    float torque_response_tau_sec;  // ECU torque control lag (~50-90ms initial, ~200-250ms full convergence)
    float base_na_torque_lb_ft;     // Naturally aspirated torque at current RPM
    float max_desired_torque_lb_ft; // ECU requested torque at WOT (can exceed NA)
    float torque_per_psi_boost;     // Additional torque per PSI boost (MAF-based, ~30 lb-ft/psi)

    // Regulator dynamics
    float regulator_nominal_psi;    // Target regulator pressure (10 PSI)
    float regulator_sag_coeff;      // Pressure drop under load (0.0 = perfect, 0.1 = 10% sag)

    // Exhaust/turbine dynamics
    float exhaust_tau_sec;          // Exhaust pressure lag
    float exhaust_pressure_psi;     // Peak pre-turbine pressure at WOT
    float spool_rpm_start;          // RPM where spool begins
    float spool_rpm_full;           // RPM for full exhaust energy

    // RPM dynamics (single-mass drivetrain)
    bool rpm_dynamics_enable;       // Enable RPM integration from torque
    float engine_inertia_kg_m2;     // Equivalent inertia at crank
    float load_torque_lb_ft;        // Base load torque (drivetrain + vehicle)
    float load_torque_per_rpm;      // Viscous load torque per RPM
} PlantParams_t;

/**
 * Initialize plant simulator
 * @param state Plant state structure to initialize
 * @param params Physics parameters
 */
void PlantSim_Init(PlantState_t *state, const PlantParams_t *params);

/**
 * Step the plant forward in time
 * @param state Plant state
 * @param params Physics parameters
 * @param pwm_duty Controller PWM output (0.0-1.0)
 * @param dt_sec Time step (seconds)
 */
void PlantSim_Step(PlantState_t *state, const PlantParams_t *params, float pwm_duty, float dt_sec);

/**
 * Set driver throttle input (simulates driver pedal input)
 * @param state Plant state
 * @param throttle Throttle position 0.0-1.0
 */
void PlantSim_SetThrottle(PlantState_t *state, float throttle);

/**
 * Set engine RPM (simulates engine speed from drivetrain)
 * @param state Plant state
 * @param rpm Engine RPM
 */
void PlantSim_SetRPM(PlantState_t *state, float rpm);

/**
 * Get default physics parameters (conservative baseline)
 * @return Default plant parameters
 */
PlantParams_t PlantSim_GetDefaultParams(void);

#endif // PLANT_SIMULATOR_H
