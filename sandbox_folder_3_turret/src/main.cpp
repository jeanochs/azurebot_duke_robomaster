
/*
 * Copyright (c) 2020-2021 Advanced Robotics at the University of Washington <robomstr@uw.edu>
 *
 * This file is part of taproot-examples.
 *
 * taproot-examples is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * taproot-examples is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with taproot-examples.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "tap/board/board.hpp"
#include "tap/communication/can/can_rx_handler.hpp"
#include "tap/communication/can/can_rx_listener.hpp"

#include "drivers_singleton.hpp"

#include <cmath>
#include <algorithm>
#include <vector>

static constexpr uint32_t LED_BLINK_PERIOD = 1000;
static constexpr tap::motor::MotorId MOTOR_ID_1 = tap::motor::MOTOR1;
static constexpr tap::motor::MotorId MOTOR_ID_2 = tap::motor::MOTOR2;
static constexpr tap::motor::MotorId MOTOR_ID_3 = tap::motor::MOTOR3;
static constexpr tap::motor::MotorId MOTOR_ID_4 = tap::motor::MOTOR4;
static constexpr tap::motor::MotorId MOTOR_ID_5 = tap::motor::MOTOR5;
static constexpr tap::motor::MotorId MOTOR_ID_6 = tap::motor::MOTOR6;
static constexpr tap::can::CanBus INPUT_BUS = tap::can::CanBus::CAN_BUS2;
static constexpr tap::can::CanBus MOTOR_BUS = tap::can::CanBus::CAN_BUS1;
static constexpr int DESIRED_RPM = 1000;

tap::communication::serial::Remote::Channel right_ver = tap::communication::serial::Remote::Channel::RIGHT_VERTICAL;
tap::communication::serial::Remote::Channel left_ver = tap::communication::serial::Remote::Channel::LEFT_VERTICAL;
tap::communication::serial::Remote::Channel right_hor = tap::communication::serial::Remote::Channel::RIGHT_HORIZONTAL;
tap::communication::serial::Remote::Channel left_hor = tap::communication::serial::Remote::Channel::LEFT_HORIZONTAL;

// Motors under control of Type A
tap::motor::DjiMotor motor1(src::DoNotUse_getDrivers(), MOTOR_ID_1, INPUT_BUS, false, "cool motor_1");
tap::motor::DjiMotor motor2(src::DoNotUse_getDrivers(), MOTOR_ID_2, INPUT_BUS, false, "cool motor_2");
tap::motor::DjiMotor motor3(src::DoNotUse_getDrivers(), MOTOR_ID_3, INPUT_BUS, false, "cool motor_3");
tap::motor::DjiMotor motor4(src::DoNotUse_getDrivers(), MOTOR_ID_4, INPUT_BUS, false, "cool motor_4");

// Motors controlled by the Type C 
tap::motor::DjiMotor motor5(src::DoNotUse_getDrivers(), MOTOR_ID_5, MOTOR_BUS, false, "cool motor_5");
tap::motor::DjiMotor motor6(src::DoNotUse_getDrivers(), MOTOR_ID_6, MOTOR_BUS, false, "cool motor_6");


tap::arch::PeriodicMilliTimer sendMotorTimeout(5);

float control_turret(float left_x) {
	return left_x * 10;
}

// Class that extends CanRxListener
class Turret_Query : public tap::can::CanRxListener {
	public:
		Turret_Query(src::Drivers* driver, uint32_t id, tap::can::CanBus cb) : tap::can::CanRxListener(driver, id, cb) {
			p_driver = driver;
			motor5.initialize();
			motor6.initialize();

		
		}

		 void processMessage(const modm::can::Message& message) override {
			 motor5.setDesiredOutput((int32_t)(message.data)*2000);
			motor6.setDesiredOutput(1000);
			myMessage = message;
		 }

   	private:
	 	 modm::can::Message myMessage;
		 src::Drivers* p_driver;
		 tap::motor::DjiMotor* main_motor;

};


std::vector<float> motorRPMs(float right_x, float right_y, int desiredRPM){
	
	//rotation direction corresponding to forwards and to the right
	std::vector<float> vertical = {-1.0f, 1.0f, 1.0f, -1.0f};
	std::vector<float> horizontal = {1.0f, 1.0f, -1.0f, -1.0f};

	//initialize arrays to hold scaled components of each direction
	std::vector<float> scaled_vertical(4);
	std::vector<float> scaled_horizontal(4);

	//final vector to return
	std::vector<float> ret(4);

	//scale vectors by component of stick displacement and by desired rpm for each direction
	std::transform(vertical.begin(), vertical.end(), scaled_vertical.begin(), [=](float y) { return y * right_y * desiredRPM; });
	std::transform(horizontal.begin(), horizontal.end(), scaled_horizontal.begin(), [=](float x) { return x * right_x * desiredRPM; });

	//add vectors to get final rpms for each motor to have motion in desired direction
	std::transform(scaled_vertical.begin(), scaled_vertical.end(), scaled_horizontal.begin(), ret.begin(), std::plus<float>());

	return ret;
}

std::vector<float> comprehensiveMotorRPMs(float right_x, float right_y, float left_x, int desiredRPM){
	
	//rotation direction corresponding to forwards and to the right
	std::vector<float> vertical = {-1.0f, 1.0f, 1.0f, -1.0f};
	std::vector<float> horizontal = {1.0f, 1.0f, -1.0f, -1.0f};
	//rotation direction corresponding to spinning clockwise
	std::vector<float> clockWise = {1.0f, 1.0f, 1.0f, 1.0f};

	//initialize arrays to hold scaled components of each direction
	std::vector<float> scaled_vertical(4);
	std::vector<float> scaled_horizontal(4);
	std::vector<float> scaled_rotation(4);

	//final vector to return
	std::vector<float> translational(4);
	std::vector<float> ret(4);

	//scale vectors by component of stick displacement and by desired rpm for each direction

	std::transform(vertical.begin(), vertical.end(), scaled_vertical.begin(), [=](float y) { return y * right_y * desiredRPM; });
	std::transform(horizontal.begin(), horizontal.end(), scaled_horizontal.begin(), [=](float x) { return x * right_x * desiredRPM; });
	//find speed of spinning by component of stick displacement and by desired rpm for each direction
	std::transform(clockWise.begin(), clockWise.end(), scaled_rotation.begin(), [=](float r) { return r * left_x * desiredRPM; });

	//add vectors to get final rpms for each motor to have motion in desired direction
	std::transform(scaled_vertical.begin(), scaled_vertical.end(), scaled_horizontal.begin(), translational.begin(), std::plus<float>());
	std::transform(translational.begin(), translational.end(), scaled_rotation.begin(), ret.begin(), std::plus<float>());

	return ret;
}

int main()
{

    /*
     * NOTE: We are using DoNotUse_getDrivers here because in the main
     *      robot loop we must access the singleton drivers to update
     *      IO states and run the scheduler.
     */

	/* Surya
	 * Date 2/16/2025
	 * Updated code to move in any direction, 
	 * but unable to resolve issues w/ transform--why isn't it recognized as part of std namespace even when algorithm is included... 
	 */

	/* Surya
	 * Date 2/24/2025
	 * updated moveset and verified functionality: strafing and rotation work!
	 */


	src::driversFunc drivers = src::DoNotUse_getDrivers;
	std::vector<float> setMotorRPMs = {0.0f, 0.0f, 0.0f, 0.0f};


	// Declaring the RX listener class
	//Turret_Query turret_listener = tap::can::CanRxListener(drivers, 1, CAN_BUS);

    Board::initialize();
    drivers()->leds.init();
	drivers()->can.initialize();
	drivers()->remote.initialize();


	Turret_Query turret_listener = Turret_Query(drivers(), 0x1fe, INPUT_BUS);
	turret_listener.attachSelfToRxHandler();

	// Sample CAN message
	modm::can::Message sample_msg(0x1fe, 10);

    while (1) {
		drivers()->remote.read();

		//Get values of remote x-y and store
		float rightX = drivers()->remote.getChannel(right_hor);
		float rightY = drivers()->remote.getChannel(right_ver);
		float leftX = drivers()->remote.getChannel(left_hor);
		float leftY = drivers()->remote.getChannel(left_ver);

		if (sendMotorTimeout.execute()) {
			setMotorRPMs = comprehensiveMotorRPMs(rightX, rightY, leftX, DESIRED_RPM);

			sample_msg.data[0] = (uint8_t)(rightX*100);
			sample_msg.data[1] = (uint8_t)(rightY*100);
			sample_msg.data[2] = (uint8_t)(leftX*100);
			sample_msg.data[3] = (uint8_t)(leftY*100);
			sample_msg.setExtended(false);

			motor5.setDesiredOutput(leftX*2000);
			motor6.setDesiredOutput(leftY*2000);

			//drivers()->can.sendMessage(INPUT_BUS, sample_msg);

			drivers()->can.sendMessage(INPUT_BUS, sample_msg);
			drivers()->djiMotorTxHandler.encodeAndSendCanData();

		}

        drivers()->canRxHandler.pollCanData();
        modm::delay_us(10);


    }
    return 0;
}
