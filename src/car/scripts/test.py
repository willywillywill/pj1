#!/usr/bin/env python3

from Rosmaster_Lib import Rosmaster


bot = Rosmaster(com="/dev/ttyUSB0")
bot.set_beep(0)
