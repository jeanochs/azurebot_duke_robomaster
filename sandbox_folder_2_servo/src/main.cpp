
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

    bool aSet = true;

	uint64_t gen_motor_torque = 1000;

    while (1)
    {
		// Edited from the LED file. Will continue to edit as I get more comfortable.
		// Looks like I will have to call the low-level message thingy somehow...
		// Can't just pass a string.
		uint8_t data[8];
		data[0] = gen_motor_torque >> 8;
		data[1] = gen_motor_torque & 0xFF;
		data[2] = gen_motor_torque >> 8;
		data[3] = gen_motor_torque & 0xFF;
		data[4] = gen_motor_torque >> 8;
		data[5] = gen_motor_torque & 0xFF;
		data[6] = gen_motor_torque >> 8;
		data[7] = gen_motor_torque & 0xFF;

		modm::can::Message mess = modm::can::Message(0, 12, gen_motor_torque);

		drivers()->can.sendMessage(tap::can::CanBus::CAN_BUS2, mess);

		/*
        modm::delay_ms(LED_BLINK_PERIOD / 2);
        drivers->leds.set(tap::gpio::Leds::A, !aSet);
        aSet = !aSet;
		*/
    }
    return 0;
}
