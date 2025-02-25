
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

#include "drivers_singleton.hpp"

#include <cmath>
#include <algorithm>
#include <vector>

static constexpr uint32_t LED_BLINK_PERIOD = 1000;
static constexpr tap::motor::MotorId MOTOR_ID_1 = tap::motor::MOTOR1;
static constexpr tap::motor::MotorId MOTOR_ID_2 = tap::motor::MOTOR2;
static constexpr tap::motor::MotorId MOTOR_ID_3 = tap::motor::MOTOR3;
static constexpr tap::motor::MotorId MOTOR_ID_4 = tap::motor::MOTOR4;
static constexpr tap::can::CanBus CAN_BUS = tap::can::CanBus::CAN_BUS1;
static constexpr int DESIRED_RPM = 1000;

tap::motor::DjiMotor motor1(src::DoNotUse_getDrivers(), MOTOR_ID_1, CAN_BUS, false, "cool motor_1");
tap::motor::DjiMotor motor2(src::DoNotUse_getDrivers(), MOTOR_ID_2, CAN_BUS, false, "cool motor_2");
tap::motor::DjiMotor motor3(src::DoNotUse_getDrivers(), MOTOR_ID_3, CAN_BUS, false, "cool motor_3");
tap::motor::DjiMotor motor4(src::DoNotUse_getDrivers(), MOTOR_ID_4, CAN_BUS, false, "cool motor_4");

tap::communication::serial::Remote::Channel right_ver = tap::communication::serial::Remote::Channel::RIGHT_VERTICAL;
tap::communication::serial::Remote::Channel left_ver = tap::communication::serial::Remote::Channel::LEFT_VERTICAL;
tap::communication::serial::Remote::Channel right_hor = tap::communication::serial::Remote::Channel::RIGHT_HORIZONTAL;
tap::communication::serial::Remote::Channel left_hor = tap::communication::serial::Remote::Channel::LEFT_HORIZONTAL;


tap::arch::PeriodicMilliTimer sendMotorTimeout(2);

float prevRightX = 0.0f;
float prevRightY = 0.0f;
float prevLeftX = 0.0f;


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

    Board::initialize();
    drivers()->leds.init();
	drivers()->can.initialize();
	drivers()->remote.initialize();

	motor1.initialize();
	motor2.initialize();
	motor3.initialize();
	motor4.initialize();

	std::vector<float> setMotorRPMs = {0.0f, 0.0f, 0.0f, 0.0f};

    while (1)
    {
		// First, read the remote values.
		drivers()->remote.read();
		
		//Get values of remote x-y and store
		float rightX = drivers()->remote.getChannel(right_hor);
		float rightY = drivers()->remote.getChannel(right_ver);
		float leftX = drivers()->remote.getChannel(left_hor);

				
		if(sendMotorTimeout.execute()){

			//if remote input has changed
			// if(rightX != prevRightX || rightY != prevRightY){
			setMotorRPMs = comprehensiveMotorRPMs(rightX, rightY, leftX, DESIRED_RPM);
			// }

			motor1.setDesiredOutput(setMotorRPMs[0]);
			motor2.setDesiredOutput(setMotorRPMs[1]);
			motor3.setDesiredOutput(setMotorRPMs[2]);
			motor4.setDesiredOutput(setMotorRPMs[3]);

			drivers()->djiMotorTxHandler.encodeAndSendCanData();

			// if(rightX != prevRightX || rightY != prevRightY || leftX != prevLeftX){
			// 	std::vector<float> setMotorRPMs = comprehensiveMotorRPMs(rightX, rightY, leftX, DESIRED_RPM);

			// 	motor1.setDesiredOutput(setMotorRPMs[0]);
			// 	motor2.setDesiredOutput(setMotorRPMs[1]);
			// 	motor3.setDesiredOutput(setMotorRPMs[2]);
			// 	motor4.setDesiredOutput(setMotorRPMs[3]);

			// 	drivers()->djiMotorTxHandler.encodeAndSendCanData();
			// }

		}

		//update previous inputs for future logic
		prevRightX = rightX;
		prevRightY = rightY;
		prevLeftX = leftX;


        drivers()->canRxHandler.pollCanData();
        modm::delay_us(10);
    }
    return 0;
}
