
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


int main()
{
    /*
     * NOTE: We are using DoNotUse_getDrivers here because in the main
     *      robot loop we must access the singleton drivers to update
     *      IO states and run the scheduler.
     */

	/* Jalani Eanochs
	 * Date 1/9/2025
	 * Finally got this to work; just had issues with the function decalration.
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

    while (1)
    {
		// First, read the remote values.
		drivers()->remote.read();



        if (sendMotorTimeout.execute())
        {
            // pidController.runControllerDerivateError(DESIRED_RPM - motor.getShaftRPM(), 1);
			// Now, with the remote values read, the stick values from the right only will be used to control the motors in a very basic manner.
			if (drivers()->remote.getChannel(right_hor) >= 0.1) {
				motor1.setDesiredOutput(DESIRED_RPM);
				motor2.setDesiredOutput(DESIRED_RPM);
				motor3.setDesiredOutput(-DESIRED_RPM);
				motor4.setDesiredOutput(-DESIRED_RPM);
			}

			else if (drivers()->remote.getChannel(right_ver) >= 0.1) {
				motor1.setDesiredOutput(-DESIRED_RPM);
				motor2.setDesiredOutput(DESIRED_RPM);
				motor3.setDesiredOutput(DESIRED_RPM);
				motor4.setDesiredOutput(-DESIRED_RPM);
			}

			else if (drivers()->remote.getChannel(right_hor) <= -0.1) {
				motor1.setDesiredOutput(-DESIRED_RPM);
				motor2.setDesiredOutput(-DESIRED_RPM);
				motor3.setDesiredOutput(DESIRED_RPM);
				motor4.setDesiredOutput(DESIRED_RPM);
			}

			else if (drivers()->remote.getChannel(right_ver) <= -0.1) {
				motor1.setDesiredOutput(DESIRED_RPM);
				motor2.setDesiredOutput(-DESIRED_RPM);
				motor3.setDesiredOutput(-DESIRED_RPM);
				motor4.setDesiredOutput(DESIRED_RPM);
			}

			else { 
				motor1.setDesiredOutput(0);
				motor2.setDesiredOutput(0);
				motor3.setDesiredOutput(0);
				motor4.setDesiredOutput(0);
			}


            drivers()->djiMotorTxHandler.encodeAndSendCanData();
        }

        drivers()->canRxHandler.pollCanData();
        modm::delay_us(10);
    }
    return 0;
}
