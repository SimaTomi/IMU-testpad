#include <Wire.h>

// ============ High-level States =============
enum class MachineState{
    INIT,
    IDLE,
    HOME,
    MANUAL_MOVE,
    PROGRAM_MOVE,
    STOPPING,
    FAULT
};

MachineState CurrentState = MachineState::INIT;
MachineState PreviousState = MachineState::INIT;

bool NewStateEntered = true;
unsigned long StateEntryTime = 0;


// ============ Low-level States: INIT =============
enum class InitState{
  BEGIN_INIT,
  INIT_SERVOS,
  INIT_SENSORS,
  CHECK_SYSTEM,
  COMPLETE_INIT
};

InitState CurrentInitState = InitState::BEGIN_INIT;
InitState PreviousInitState = InitState::BEGIN_INIT;

bool NewInitStateEntered = true;
unsigned long InitStateEntryTime = 0;


// ============ Low-level States: HOME =============
enum class HomeState{
  BEGIN_HOME,
  ROTATE_X,
  ROTATE_Y,
  ROTATE_Z,
  COMPLETE_HOME
};

HomeState CurrentHomeState = HomeState::BEGIN_HOME;
HomeState PreviousHomeState = HomeState::BEGIN_HOME;

bool NewHomeStateEntered = true;
unsigned long HomeStateEntryTime = 0;


// ============ Low-level States: MANUAL_MOVE =============
enum class ManualState{
  BEGIN_MANUAL,
  READ_CODE,
  ROTATE,
  COMPLETE_MANUAL
};

ManualState CurrentManualState = ManualState::BEGIN_MANUAL;
ManualState PreviousManualState = ManualState::BEGIN_MANUAL;

bool NewManualStateEntered = true;
unsigned long ManualStateEntryTime = 0;


// ============ Low-level States: STOPPING =============
enum class StoppingState{
  BEGIN_STOP,
  AXIS_STOP,
  COMPLETE_STOP
};

StoppingState CurrentStoppingState = StoppingState::BEGIN_STOP;
StoppingState PreviousStoppingState = StoppingState::BEGIN_STOP;

bool NewStoppingStateEntered = true;
unsigned long StoppingStateEntryTime = 0;


// ============ Low-level States: FAULT =============
enum class FaultState{
  ENTER_FAULT,
  SAFE_OUTPUTS,
  WAIT_FOR_RESET
};

FaultState CurrentFaultState = FaultState::ENTER_FAULT;
FaultState PreviousFaultState = FaultState::ENTER_FAULT;

bool NewFaultStateEntered = true;
unsigned long FaultStateEntryTime = 0;


// ============ IMU, Servo Variables =============
//AS5600 encoder
float Xangle = 0.0;
float Yangle = 0.0;
float Zangle = 0.0;

float XtargetAngle = 0.0;
float YtargetAngle = 0.0;
float ZtargetAngle = 0.0;

// HOME status
bool XaxisHomed = false;
bool YaxisHomed = false;
bool ZaxisHomed = false;
bool MachineHomed = false;

// INIT status
bool ServosInitialized = false;
bool SensorsInitialized = false;
bool SystemReady = false;

// FAULT status
bool EmergencyStopActive = false;
bool FaultActive = false;


// ============ Function Definitions =============
// Loop functions
void checkSafety();
void readInputs();
void updateCurrentState();
void updateServoMovement();

// High-level state functions
void updateInit();
void updateIdle();
void updateHome();
void updateManualMove();
void updateProgramMove();
void updateStopping();
void updateFault();

// INIT state functions
void updateBeginInit();
void updateInitServos();
void updateInitSensors();
void updateCheckSystem();
void updateCompleteInit();

// State change functions
void changeState(MachineState NewState);
void changeInitState(InitState NewInitState);
void changeHomeState(HomeState NewHomeState);
void changeManualState(ManualState NewManualState);
void changeStoppingState(StoppingState NewStoppingState);
void changeFaultState(FaultState NewFaultState);




// ================================ SETUP ========================================
void setup() {
  Serial.begin(115200);

  Wire.begin();

  StateEntryTime = millis();
  InitStateEntryTime = millis();

  Serial.println("IMU testpad starting");
}


// ================================ MAIN LOOP ========================================
void loop() {
  checkSafety();
  readInputs();
  updateCurrentState();
  updateServoMovement();
}



// ================================ State Machine ====================================
void updateCurrentState() {
    MachineState StateBeforeUpdate = CurrentState;

    switch (CurrentState) {
        case MachineState::INIT:
            updateInit();
            break;

        case MachineState::IDLE:
            updateIdle();
            break;

        case MachineState::HOME:
            updateHome();
            break;

        case MachineState::MANUAL_MOVE:
            updateManualMove();
            break;

        case MachineState::PROGRAM_MOVE:
            updateProgramMove();
            break;

        case MachineState::STOPPING:
            updateStopping();
            break;

        case MachineState::FAULT:
            updateFault();
            break;

        default:
            changeState(MachineState::FAULT);
            break;
    }

    if (StateBeforeUpdate == CurrentState) {
        NewStateEntered = false;
    }
}

void updateInit() {
    // Reset the INIT sequence when entering INIT.
    if (NewStateEntered) {
        changeInitState(InitState::BEGIN_INIT);
    }

    InitState InitStateBeforeUpdate = CurrentInitState;

    switch (CurrentInitState) {
        case InitState::BEGIN_INIT:
            updateBeginInit();
            break;

        case InitState::INIT_SERVOS:
            updateInitServos();
            break;

        case InitState::INIT_SENSORS:
            updateInitSensors();
            break;

        case InitState::CHECK_SYSTEM:
            updateCheckSystem();
            break;

        case InitState::COMPLETE_INIT:
            updateCompleteInit();
            break;

        default:
            changeState(MachineState::FAULT);
            break;
    }

    if (InitStateBeforeUpdate == CurrentInitState) {
        NewInitStateEntered = false;
    }
}

void updateIdle() {
    // TODO:
    // Wait for valid serial commands.
    // Accept HOME or manual-movement requests.
    // Reject movement commands if the system is not ready.
}

void updateHome() {
    // TODO:
    // Implement the HomeState state machine.
    // Move X, Y and Z to their reference orientations.
}

void updateManualMove() {
    // TODO:
    // Implement the ManualState state machine.
    // Select the movement mode, axes and target angles.
}

void updateProgramMove() {
    // Intentionally not implemented yet.
}

void updateStopping() {
    // TODO:
    // Implement the StoppingState state machine.
}

void updateFault() {
    // TODO:
    // Implement fault handling and reset conditions.
    // A software state alone is not a substitute
    // for a hardware emergency-stop circuit.
}

// ================================ Functions ========================================

// INIT State:
void updateBeginInit() {
    if (NewInitStateEntered) {
        InitStateEntryTime = millis();

        ServosInitialized = false;
        SensorsInitialized = false;
        SystemReady = false;

        MachineHomed = false;
        XaxisHomed = false;
        YaxisHomed = false;
        ZaxisHomed = false;

        Serial.println("INIT: Starting initialization");

        NewInitStateEntered = false;
    }

    changeInitState(InitState::INIT_SERVOS);
}

void updateInitServos() {
    if (NewInitStateEntered) {
        InitStateEntryTime = millis();

        Serial.println("INIT: Initializing PCA9685");

        NewInitStateEntered = false;

        // TODO:
        // Initialize the PCA9685.
        // Set the required servo PWM frequency.
        // Set safe initial servo commands.
        //
        // Set ServosInitialized = true only
        // after successful initialization.
    }

    // TODO:
    // If ServosInitialized:
    //     changeInitState(InitState::INIT_SENSORS);
    //
    // If initialization fails:
    //     changeState(MachineState::FAULT);
}

void updateInitSensors() {
    if (NewInitStateEntered) {
        InitStateEntryTime = millis();

        Serial.println("INIT: Initializing angle sensors");

        NewInitStateEntered = false;

        // TODO:
        // Initialize/check the I2C multiplexer.
        // Detect all three AS5600 sensors.
        //
        // Set SensorsInitialized = true only
        // after successful checks.
    }

    // TODO:
    // If SensorsInitialized:
    //     changeInitState(InitState::CHECK_SYSTEM);
    //
    // If initialization fails:
    //     changeState(MachineState::FAULT);
}

void updateCheckSystem() {
    if (NewInitStateEntered) {
        InitStateEntryTime = millis();

        Serial.println("INIT: Checking system");

        NewInitStateEntered = false;

        // TODO:
        // Verify that the required devices respond.
        // Check that sensor readings are valid.
        // Check the emergency-stop input.
    }

    // TODO:
    // If all required checks pass:
    //     SystemReady = true;
    //     changeInitState(InitState::COMPLETE_INIT);
    //
    // Otherwise:
    //     changeState(MachineState::FAULT);
}

void updateCompleteInit() {
    if (NewInitStateEntered) {
        InitStateEntryTime = millis();

        Serial.println("INIT: Initialization complete");

        NewInitStateEntered = false;
    }

    if (SystemReady) {
        changeState(MachineState::IDLE);
    }
}

// Safety:
void checkSafety() {
    // TODO:
    // Read the hardware emergency-stop signal.
    // Detect critical faults.
    // Ensure the hardware can disable servo motion safely.

    if (EmergencyStopActive || FaultActive) {
        if (CurrentState != MachineState::FAULT) {
            changeState(MachineState::FAULT);
        }
    }
}

// Inputs
void readInputs() {
    // TODO:
    // Read and parse USB serial commands.
    // Read X, Y and Z angles from the AS5600 sensors.
    // Do not block the main loop while waiting for commands.
}

// Servo movement:
void updateServoMovement() {
    // TODO:
    // Update servo commands without blocking the main loop.
    // Use measured angles for feedback where appropriate.
}

// State change:
void changeState(MachineState NewState) {
  if (CurrentState == NewState) {
    return;
  }

  PreviousState = CurrentState;
  CurrentState = NewState;

  NewStateEntered = true;
  StateEntryTime = millis();
}

void changeInitState(InitState NewInitState) {
  if (CurrentInitState == NewInitState) {
    return;
  }

  PreviousInitState = CurrentInitState;
  CurrentInitState = NewInitState;

  NewInitStateEntered = true;
  InitStateEntryTime = millis();
}

void changeHomeState(HomeState NewHomeState) {
  if (CurrentHomeState == NewHomeState) {
    return;
  }

  PreviousHomeState = CurrentHomeState;
  CurrentHomeState = NewHomeState;

  NewHomeStateEntered = true;
  HomeStateEntryTime = millis();
}

void changeManualState(ManualState NewManualState) {
  if (CurrentManualState == NewManualState) {
    return;
  }

  PreviousManualState = CurrentManualState;
  CurrentManualState = NewManualState;

  NewManualStateEntered = true;
  ManualStateEntryTime = millis();
}

void changeStoppingState(StoppingState NewStoppingState) {
  if (CurrentStoppingState == NewStoppingState) {
    return;
  }

  PreviousStoppingState = CurrentStoppingState;
  CurrentStoppingState = NewStoppingState;

  NewStoppingStateEntered = true;
  StoppingStateEntryTime = millis();
}

void changeFaultState(FaultState NewFaultState) {
  if (CurrentFaultState == NewFaultState) {
    return;
  }

  PreviousFaultState = CurrentFaultState;
  CurrentFaultState = NewFaultState;

  NewFaultStateEntered = true;
  FaultStateEntryTime = millis();
}