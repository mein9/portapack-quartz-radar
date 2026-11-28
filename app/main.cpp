/*
 * Copyright (C) 2026 mein9
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; see the file COPYING.  If not, write to
 * the Free Software Foundation, Inc., 51 Franklin Street,
 * Boston, MA 02110-1301, USA.
 */

#include "ui.hpp"
#include "ui_quartz_radar.hpp"
#include "ui_navigation.hpp"
#include "external_app.hpp"

namespace ui::external_app::quartz_radar {

void initialize_app(ui::NavigationView& nav) {
    nav.push<QuartzRadarView>();
}

}  // namespace ui::external_app::quartz_radar

extern "C" {

__attribute__((section(".external_app.app_quartz_radar.application_information"), used))
application_information_t _application_information_quartz_radar = {
    /*.memory_location = */ (uint8_t*)0x00000000,
    /*.externalAppEntry = */ ui::external_app::quartz_radar::initialize_app,
    /*.header_version = */ CURRENT_HEADER_VERSION,
    /*.app_version = */ VERSION_MD5,

    /*.app_name = */ "Quartz Radar",
    // 16x16 polar radar icon with crosshairs, sweep ray, and crystal blips (LSB-first)
    /*.bitmap_data = */ {
        0xE0, 0x07,  // row 0:  .....XXXXXX.....
        0x18, 0x18,  // row 1:  ...XX......XX...
        0x04, 0x20,  // row 2:  ..X..........X..
        0x82, 0x41,  // row 3:  .X.....XX.....X.
        0x82, 0x46,  // row 4:  .X.....X.XX...X.
        0x91, 0x8A,  // row 5:  X...X..X.X.X...X
        0xA1, 0x89,  // row 6:  X....X.X..X....X
        0xFF, 0xFF,  // row 7:  XXXXXXXXXXXXXXXX
        0xFF, 0xFF,  // row 8:  XXXXXXXXXXXXXXXX
        0x81, 0x81,  // row 9:  X......XX......X
        0x99, 0x81,  // row 10: X..XX..XX......X
        0x9A, 0x41,  // row 11: .X.XX..XX.....X.
        0x82, 0x49,  // row 12: .X.....XX..X..X.
        0x04, 0x20,  // row 13: ..X..........X..
        0x18, 0x18,  // row 14: ...XX......XX...
        0xE0, 0x07,  // row 15: .....XXXXXX.....
    },
    /*.icon_color = */ ui::Color::cyan().v,
    /*.menu_location = */ app_location_t::RX,
    /*.desired_menu_position = */ -1,

    /*.m4_app_tag = */ {'P', 'Q', 'R', 'Z'},
    /*.m4_app_offset = */ 0x00000000,  // filled at build time by export_external_apps.py
};

}  // extern "C"
