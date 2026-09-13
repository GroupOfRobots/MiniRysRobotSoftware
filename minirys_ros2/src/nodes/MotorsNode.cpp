#include "minirys_ros2/nodes/MotorsNode.hpp"

#include <chrono>
#include <functional>
#include <algorithm>

using namespace std::chrono_literals;
using std::placeholders::_1;

MotorsNode::MotorsNode(rclcpp::NodeOptions options):
	Node("motors_ve", options),
	speedL(0.0f),
	speedR(0.0f){
	this->declare_parameter("updateFrequency", rclcpp::ParameterValue(100.0));
	this->declare_parameter("stepsPerRevolution", rclcpp::ParameterValue(200.0));
	this->declare_parameter("maxSpeed", rclcpp::ParameterValue(2.0 * M_PI));
	this->declare_parameter("acceleration", rclcpp::ParameterValue(2.0 * M_PI));
    this->declare_parameter("wheelRadius", rclcpp::ParameterValue(0.0));
	// KVALs as parameters -- the supply current limit requires
	// tuning the current draw without rebuilding the package.
	this->declare_parameter("kvalHoldIdle", rclcpp::ParameterValue(0x09));
	this->declare_parameter("kvalHoldBalancing", rclcpp::ParameterValue(0x36));
	this->declare_parameter("kvalRun", rclcpp::ParameterValue(0x36));

	// BEMF compensation registers exposed as parameters
	this->declare_parameter("bemfIntSpeed", rclcpp::ParameterValue(0x165A));
	this->declare_parameter("bemfStSlp", rclcpp::ParameterValue(0x14));
	this->declare_parameter("bemfFnSlpAcc", rclcpp::ParameterValue(0x66));
	this->declare_parameter("bemfFnSlpDec", rclcpp::ParameterValue(0x66));

	auto period = std::chrono::duration<double>(1.0 / this->get_parameter("updateFrequency").as_double());
	RCLCPP_INFO_STREAM(this->get_logger(), "Got param: update period (s) " << period.count());
	this->stepsPerRevolution = this->get_parameter("stepsPerRevolution").as_double();
	RCLCPP_INFO_STREAM(this->get_logger(), "Got param: stepsPerRevolution " << this->stepsPerRevolution);
	this->maxSpeed = this->get_parameter("maxSpeed").as_double();
	RCLCPP_INFO_STREAM(this->get_logger(), "Got param: maxSpeed " << this->maxSpeed);
	// Max speed in steps per second
	auto maxSpeedSPS = this->maxSpeed / 2.0 / M_PI * this->stepsPerRevolution;
	auto fullSpeedSPS = maxSpeedSPS * 0.5;
	auto acceleration = this->get_parameter("acceleration").as_double();
	RCLCPP_INFO_STREAM(this->get_logger(), "Got param: acceleration " << acceleration);
	// Acceleration in steps per second
	auto accelerationSPS = acceleration / 2.0 / M_PI * this->stepsPerRevolution;

    this->wheelRadius = this->get_parameter("wheelRadius").as_double();
    RCLCPP_INFO_STREAM(this->get_logger(), "Got param: wheel radius " << this->wheelRadius);

    RCLCPP_INFO_STREAM(this->get_logger(), "L6470: initializing");
    this->motors = std::make_shared<Motors>(0, GPIO_RESET_OUT);

	RCLCPP_INFO_STREAM(this->get_logger(), "L6470: resetting");
	this->motors->resetDevice();
	std::this_thread::sleep_for(10ms);

	RCLCPP_INFO_STREAM(this->get_logger(), "L6470: configuring");
	// Set OSCIN pin of right stepper motor driver to be driven by the OSCOUT of left motor driver, in order to synchronize clocks
    this->motors->setOscillatorMode(L6470_CONFIG_OSC_EXT_CLK_16MHZ, LEFT_MOTOR);
    this->motors->setOscillatorMode(L6470_CONFIG_OSC_INT_16MHZ_OSCOUT_16MHZ, RIGHT_MOTOR);
	this->motors->setPWMFrequency(L6470_CONFIG_PWM_INT_DIV_2, L6470_CONFIG_PWM_DEC_MUL_2);
	// Other CONFIG register values
	this->motors->setPowSlewRate(L6470_CONFIG_POW_SR_260V_us);
	this->motors->setSwitchModeConfig(TL6470_CONFIG_SW_MODE_USER);
	// Setup stepping, speeds etc
	this->motors->configStepSelMode(L6470_STEP_SEL_1_64);
	this->motors->setMaximumSpeed(maxSpeedSPS);
    RCLCPP_INFO_STREAM(this->get_logger(), "Got param: MaxSpeed " << maxSpeedSPS);
	this->motors->setMinimumSpeed(0);
	this->motors->setFullStepModeSpeed(fullSpeedSPS);
    //this->motors->setFullSpeed(602.7);
    RCLCPP_INFO_STREAM(this->get_logger(), "Got param: FullSpeed " << fullSpeedSPS);
	this->motors->setAcceleration(accelerationSPS);
    RCLCPP_INFO_STREAM(this->get_logger(), "Got param: Acceleration " << accelerationSPS);
	this->motors->setDeceleration(accelerationSPS);
    RCLCPP_INFO_STREAM(this->get_logger(), "Got param: Deceleration " << accelerationSPS);
	// Current/voltage settings
	this->motors->setOverCurrentThreshold(L6470_OCD_TH_3000mA);
	this->motors->setVoltageCompensation(TL6470_CONFIG_VS_COMP_ENABLE);
	Motors::BEMFConfig bemfConfig;
	this->kvalHoldIdle = static_cast<uint8_t>(this->get_parameter("kvalHoldIdle").as_int());
	this->kvalHoldBalancing = static_cast<uint8_t>(this->get_parameter("kvalHoldBalancing").as_int());
	const uint8_t kvalRunParam = static_cast<uint8_t>(this->get_parameter("kvalRun").as_int());
	this->kvalHoldRaised = false;
	RCLCPP_INFO_STREAM(
		this->get_logger(),
		"KVAL: hold idle 0x" << std::hex << static_cast<int>(this->kvalHoldIdle)
			<< "  hold balancing 0x" << static_cast<int>(this->kvalHoldBalancing)
			<< "  run 0x" << static_cast<int>(kvalRunParam) << std::dec
	);
	bemfConfig.kvalHold = this->kvalHoldIdle;   // raised to kvalHoldBalancing by receiveBalanceMode()
	bemfConfig.kvalRun = kvalRunParam;   // kvalRun from params.yaml
	bemfConfig.kvalAcc = kvalRunParam;
	bemfConfig.kvalDec = kvalRunParam;
	// Now parameter-driven (see declare_parameter above). Defaults = the old
	// hardcoded 0x165A / 0x14 / 0x66 / 0x66, so an unmodified params.yaml behaves
	// exactly as before.
	const uint16_t bemfIntSpeed = static_cast<uint16_t>(this->get_parameter("bemfIntSpeed").as_int());
	const uint8_t bemfStSlp = static_cast<uint8_t>(this->get_parameter("bemfStSlp").as_int());
	const uint8_t bemfFnSlpAcc = static_cast<uint8_t>(this->get_parameter("bemfFnSlpAcc").as_int());
	const uint8_t bemfFnSlpDec = static_cast<uint8_t>(this->get_parameter("bemfFnSlpDec").as_int());
	bemfConfig.intSpd = bemfIntSpeed;
	bemfConfig.stSlp = bemfStSlp;
	bemfConfig.fnSlpAcc = bemfFnSlpAcc;
	bemfConfig.fnSlpDec = bemfFnSlpDec;
	RCLCPP_INFO_STREAM(
		this->get_logger(),
		"BEMF: INT_SPEED 0x" << std::hex << static_cast<int>(bemfIntSpeed)
			<< "  ST_SLP 0x" << static_cast<int>(bemfStSlp)
			<< "  FN_SLP_ACC 0x" << static_cast<int>(bemfFnSlpAcc)
			<< "  FN_SLP_DEC 0x" << static_cast<int>(bemfFnSlpDec) << std::dec
	);

	this->motors->setBEMFConfig(bemfConfig);

	this->motors->setStallCurrentThreshold(0x4F);   // 2.50 A - clears the 1.9 A sweep point

	// Debug: read the parameters back to check they were set correctly
	/*auto dbgAlarm = this->motors->getParam(L6470_PARAM_ALARM_EN);
	auto dbgOcdTh = this->motors->getParam(L6470_PARAM_OCD_TH);
	auto dbgStallTh = this->motors->getParam(L6470_PARAM_STALL_TH);
	auto dbgIntSpd = this->motors->getParam(L6470_PARAM_INT_SPD);
	auto dbgStSlp = this->motors->getParam(L6470_PARAM_ST_SLP);
	auto dbgFnAcc = this->motors->getParam(L6470_PARAM_FN_SLP_ACC);
	auto dbgFnDec = this->motors->getParam(L6470_PARAM_FN_SLP_DEC);
	auto dbgKvalRun = this->motors->getParam(L6470_PARAM_KVAL_RUN);
	auto dbgKvalHld = this->motors->getParam(L6470_PARAM_KVAL_HOLD);
	auto dbgConfig = this->motors->getParam(L6470_PARAM_CONFIG);

	RCLCPP_INFO_STREAM(this->get_logger(), "ALARM_EN:   0x" << std::hex << dbgAlarm);
	RCLCPP_INFO_STREAM(this->get_logger(), "OCD_TH:     0x" << std::hex << dbgOcdTh);
	RCLCPP_INFO_STREAM(this->get_logger(), "STALL_TH:   0x" << std::hex << dbgStallTh);
	RCLCPP_INFO_STREAM(this->get_logger(), "INT_SPEED:  0x" << std::hex << dbgIntSpd);
	RCLCPP_INFO_STREAM(this->get_logger(), "ST_SLP:     0x" << std::hex << dbgStSlp);
	RCLCPP_INFO_STREAM(this->get_logger(), "FN_SLP_ACC: 0x" << std::hex << dbgFnAcc);
	RCLCPP_INFO_STREAM(this->get_logger(), "FN_SLP_DEC: 0x" << std::hex << dbgFnDec);
	RCLCPP_INFO_STREAM(this->get_logger(), "KVAL_RUN:   0x" << std::hex << dbgKvalRun);
	RCLCPP_INFO_STREAM(this->get_logger(), "KVAL_HOLD:  0x" << std::hex << dbgKvalHld);
	RCLCPP_INFO_STREAM(this->get_logger(), "CONFIG:     0x" << std::hex << dbgConfig);*/

	auto stallThreshold = this->motors->getStallCurrentThreshold(0);
	RCLCPP_INFO_STREAM(this->get_logger(), "STALL_TH: 0x" << std::hex << (int)stallThreshold[0]);

	// Motor 0 = LEFT = last IC in the daisy chain.
	for (uint8_t i = 0; i < 2; ++i) {
		this->motors->getStallCurrentThreshold(i);
		auto kh = this->motors->getParam(L6470_PARAM_KVAL_HOLD);
		auto kr = this->motors->getParam(L6470_PARAM_KVAL_RUN);
		auto cfg = this->motors->getParam(L6470_PARAM_CONFIG);
		RCLCPP_INFO_STREAM(this->get_logger(), "motor " << (int)i
			<< "  KVAL_HOLD: 0x" << std::hex << kh << "  KVAL_RUN: 0x" << kr << std::dec
			<< "  CONFIG: 0x" << std::hex << cfg << std::dec
			<< "  EN_VSCOMP: " << ((cfg & 0x0020) ? "ON" : "off"));
	}

	RCLCPP_INFO_STREAM(this->get_logger(), "L6470: setup done");

	this->motorCommandSubscription = this->create_subscription<minirys_msgs::msg::MotorCommand>(
		"internal/motor_command",
		10,
		std::bind(&MotorsNode::receiveMotorCommand, this, _1)
	);

	this->balanceModeSubscription = this->create_subscription<std_msgs::msg::Bool>(
		"balance_mode",
		10,
		std::bind(&MotorsNode::receiveBalanceMode, this, _1)
	);

	this->motorPositionLPublisher = this->create_publisher<std_msgs::msg::Float64>("internal/motor_position_l", 10);
	this->motorPositionRPublisher = this->create_publisher<std_msgs::msg::Float64>("internal/motor_position_r", 10);

	this->motorSpeedLPublisher = this->create_publisher<std_msgs::msg::Float64>("internal/motor_speed_l", 10);
	this->motorSpeedRPublisher = this->create_publisher<std_msgs::msg::Float64>("internal/motor_speed_r", 10);

	this->motorStatusLPublisher = this->create_publisher<minirys_msgs::msg::MotorDriverStatus>(
		"internal/motor_status_l",
		10
	);
	this->motorStatusRPublisher = this->create_publisher<minirys_msgs::msg::MotorDriverStatus>(
		"internal/motor_status_r",
		10
	);

//    this->jointPublisher = this->create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
	this->updateTimer = this->create_wall_timer(period, std::bind(&MotorsNode::update, this));
}

MotorsNode::~MotorsNode() {
    this->motors->stop();
	this->motors->resetDevice();
}

void MotorsNode::update() {
	std::vector<float> speeds;
	auto speedLSPS = this->speedL / (2.0 * M_PI) * this->stepsPerRevolution;
	auto speedRSPS = this->speedR / (2.0 * M_PI) * this->stepsPerRevolution;
	speeds.emplace_back(speedLSPS);
	speeds.emplace_back(speedRSPS);
    this->motors->setSpeeds(speeds);

    auto motorPositions = this->motors->getPosition();
    auto motorSpeeds = this->motors->getSpeeds();
	auto motorStatuses = this->motors->getMotorStatus();

	auto positionMessageL = std_msgs::msg::Float64();
	auto positionMessageR = std_msgs::msg::Float64();
	auto speedMessageL = std_msgs::msg::Float64();
	auto speedMessageR = std_msgs::msg::Float64();
	auto statusMessageL = minirys_msgs::msg::MotorDriverStatus();
	auto statusMessageR = minirys_msgs::msg::MotorDriverStatus();

    auto step_mode = this->motors->getMicroStepMode();
//    auto wheelsJointsPosition = sensor_msgs::msg::JointState();

	positionMessageL.data = static_cast<double>(motorPositions[LEFT_MOTOR]) * 2.0 * M_PI / (this->stepsPerRevolution * pow(2, static_cast<int>(step_mode[LEFT_MOTOR])));
	positionMessageR.data = static_cast<double>(motorPositions[RIGHT_MOTOR]) * 2.0 * M_PI / (this->stepsPerRevolution * pow(2, static_cast<int>(step_mode[RIGHT_MOTOR])));
	speedMessageL.data = static_cast<double>(motorSpeeds[LEFT_MOTOR]) * 2.0 * M_PI / (this->stepsPerRevolution * (motorStatuses[LEFT_MOTOR].direction == 0 ? 1 : -1));
	speedMessageR.data = static_cast<double>(motorSpeeds[RIGHT_MOTOR]) * 2.0 * M_PI / (this->stepsPerRevolution * (motorStatuses[RIGHT_MOTOR].direction == 0 ? 1 : -1));
    statusMessageL.hi_z = motorStatuses[LEFT_MOTOR].hiZ;
    statusMessageL.busy = motorStatuses[LEFT_MOTOR].busy;
    statusMessageL.direction = motorStatuses[LEFT_MOTOR].direction;
    statusMessageL.motor_stopped = motorStatuses[LEFT_MOTOR].motorStopped;
    statusMessageL.motor_accelerating = motorStatuses[LEFT_MOTOR].motorAcceleration;
    statusMessageL.motor_decelerating = motorStatuses[LEFT_MOTOR].motorDeceleration;
    statusMessageL.motor_const_speed = motorStatuses[LEFT_MOTOR].motorConstSpeed;
    statusMessageL.undervoltage = motorStatuses[LEFT_MOTOR].underVoltageLockout;
    statusMessageL.thermal_warning = motorStatuses[LEFT_MOTOR].thermalWarning;
    statusMessageL.thermal_shutdown = motorStatuses[LEFT_MOTOR].thermalShutdown;
    statusMessageL.overcurrent = motorStatuses[LEFT_MOTOR].overCurrent;
    statusMessageL.step_loss_a = motorStatuses[LEFT_MOTOR].stepLossA;
    statusMessageL.step_loss_b = motorStatuses[LEFT_MOTOR].stepLossB;
    statusMessageR.hi_z = motorStatuses[RIGHT_MOTOR].hiZ;
    statusMessageR.busy = motorStatuses[RIGHT_MOTOR].busy;
    statusMessageR.direction = motorStatuses[RIGHT_MOTOR].direction;
    statusMessageR.motor_stopped = motorStatuses[RIGHT_MOTOR].motorStopped;
    statusMessageR.motor_accelerating = motorStatuses[RIGHT_MOTOR].motorAcceleration;
    statusMessageR.motor_decelerating = motorStatuses[RIGHT_MOTOR].motorDeceleration;
    statusMessageR.motor_const_speed = motorStatuses[RIGHT_MOTOR].motorConstSpeed;
    statusMessageR.undervoltage = motorStatuses[RIGHT_MOTOR].underVoltageLockout;
    statusMessageR.thermal_warning = motorStatuses[RIGHT_MOTOR].thermalWarning;
    statusMessageR.thermal_shutdown = motorStatuses[RIGHT_MOTOR].thermalShutdown;
    statusMessageR.overcurrent = motorStatuses[RIGHT_MOTOR].overCurrent;
    statusMessageR.step_loss_a = motorStatuses[RIGHT_MOTOR].stepLossA;
    statusMessageR.step_loss_b = motorStatuses[RIGHT_MOTOR].stepLossB;

	statusMessageL.header.frame_id = "motor_l";
	statusMessageR.header.frame_id = "motor_r";
	statusMessageL.header.stamp = this->get_clock()->now();
	statusMessageR.header.stamp = statusMessageL.header.stamp;

//    wheelsJointsPosition.header.stamp = this->get_clock()->now();
//    wheelsJointsPosition.name.resize(2);
//    wheelsJointsPosition.position.resize(2);
//    wheelsJointsPosition.name[0] ="base_link_to_rightwheel_joint";
//    wheelsJointsPosition.position[0] = static_cast<double>(motorPositions[RIGHT_MOTOR]) * 2.0 * M_PI / (this->stepsPerRevolution * pow(2, static_cast<int>(step_mode[RIGHT_MOTOR])));
//    wheelsJointsPosition.name[1] ="base_link_to_leftwheel_joint";
//    wheelsJointsPosition.position[1] = static_cast<double>(motorPositions[LEFT_MOTOR]) * 2.0 * M_PI / (this->stepsPerRevolution * pow(2, static_cast<int>(step_mode[LEFT_MOTOR])));
//    this->jointPublisher->publish(wheelsJointsPosition);

	this->motorPositionLPublisher->publish(positionMessageL);
	this->motorPositionRPublisher->publish(positionMessageR);
	this->motorSpeedLPublisher->publish(speedMessageL);
	this->motorSpeedRPublisher->publish(speedMessageR);
	this->motorStatusLPublisher->publish(statusMessageL);
	this->motorStatusRPublisher->publish(statusMessageR);
}

void MotorsNode::receiveBalanceMode(const std_msgs::msg::Bool::SharedPtr message) {
	if (message->data == this->kvalHoldRaised) {
		return;
	}
	this->kvalHoldRaised = message->data;
	const uint8_t kval = this->kvalHoldRaised ? this->kvalHoldBalancing : this->kvalHoldIdle;
	this->motors->setHoldCurrentKVAL(kval);
	RCLCPP_INFO_STREAM(
		this->get_logger(),
		"KVAL_HOLD -> 0x" << std::hex << static_cast<int>(kval) << std::dec
			<< (this->kvalHoldRaised ? "  (balancing)" : "  (idle)")
	);
}

void MotorsNode::receiveMotorCommand(const minirys_msgs::msg::MotorCommand::SharedPtr message) {
	// Clamp the requested speeds
	this->speedL = std::min(std::max(message->speed_l, -this->maxSpeed), this->maxSpeed);
	this->speedR = std::min(std::max(message->speed_r, -this->maxSpeed), this->maxSpeed);
}
