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

#include "ui_quartz_radar.hpp"
#include "baseband_api.hpp"
#include "lpc43xx_cpp.hpp"
#include "portapack.hpp"
#include "portapack_shared_memory.hpp"
#include "string_format.hpp"
#include "ui/ui_font_fixed_5x8.hpp"

#include <cstring>

using namespace portapack;

namespace ui::external_app::quartz_radar {

// Quarter-wave sine table in Q14 (0..16384) at 5-degree steps (0..90 deg).
static constexpr int16_t SIN_Q14[19] = {
    0, 1428, 2845, 4240, 5604, 6924, 8192, 9397, 10531, 11585,
    12551, 13421, 14189, 14849, 15396, 15826, 16135, 16322, 16384};

static int16_t sin_deg_q14(int32_t deg) {
    while (deg < 0) deg += 360;
    while (deg >= 360) deg -= 360;

    int sign = 1;
    if (deg >= 180) {
        deg -= 180;
        sign = -1;
    }
    if (deg > 90) {
        deg = 180 - deg;
    }

    const int idx = deg / 5;
    const int rem = deg % 5;
    int32_t val = SIN_Q14[idx];
    if (rem != 0 && idx < 18) {
        val += ((SIN_Q14[idx + 1] - SIN_Q14[idx]) * rem) / 5;
    }
    return static_cast<int16_t>(sign * val);
}

static int16_t cos_deg_q14(int32_t deg) {
    return sin_deg_q14(deg + 90);
}

static uint64_t channel_to_freq_hz(uint8_t ch) {
    switch (ch) {
        case 37:
            return 2402000000ull;
        case 38:
            return 2426000000ull;
        case 39:
            return 2480000000ull;
        default:
            return 2402000000ull;
    }
}

static int32_t channel_to_mhz(uint8_t ch) {
    switch (ch) {
        case 37:
            return 2402;
        case 38:
            return 2426;
        case 39:
            return 2480;
        default:
            return 2402;
    }
}

static void format_signed_tenth(char* buf, size_t max_len, int32_t cppm) {
    if (max_len < 8) return;
    // Convert centi-ppm (0.01) to rounded deci-ppm (0.1)
    const int32_t dppm = (cppm >= 0) ? ((cppm + 5) / 10) : ((cppm - 5) / 10);
    const bool neg = (dppm < 0);
    const int32_t abs_d = neg ? -dppm : dppm;
    const int32_t whole = abs_d / 10;
    const int32_t frac = abs_d % 10;

    size_t pos = 0;
    buf[pos++] = neg ? '-' : '+';

    if (whole >= 100 && pos + 3 < max_len) {
        buf[pos++] = static_cast<char>('0' + (whole / 100) % 10);
        buf[pos++] = static_cast<char>('0' + (whole / 10) % 10);
        buf[pos++] = static_cast<char>('0' + (whole % 10));
    } else if (whole >= 10 && pos + 2 < max_len) {
        buf[pos++] = static_cast<char>('0' + (whole / 10) % 10);
        buf[pos++] = static_cast<char>('0' + (whole % 10));
    } else if (pos + 1 < max_len) {
        buf[pos++] = static_cast<char>('0' + (whole % 10));
    }

    if (pos + 2 < max_len) {
        buf[pos++] = '.';
        buf[pos++] = static_cast<char>('0' + frac);
    }
    buf[pos] = '\0';
}

static void format_mac_str(const uint8_t mac[6], char out[18]) {
    static constexpr char HEX[] = "0123456789ABCDEF";
    int p = 0;
    for (int i = 0; i < 6; i++) {
        out[p++] = HEX[(mac[i] >> 4) & 0x0F];
        out[p++] = HEX[mac[i] & 0x0F];
        if (i < 5) out[p++] = ':';
    }
    out[p] = '\0';
}

static void send_btlerx_channel(uint8_t ch) {
    const BTLERxConfigureMessage message{ch};
    shared_memory.baseband_message = &message;
    lpc43xx::creg::m0apptxevent::assert_event();
    while (shared_memory.baseband_message) {
        /* wait for M4 baseband to consume config message */
    }
}

static bool mac_equal(const uint8_t a[6], const uint8_t b[6]) {
    for (int i = 0; i < 6; i++) {
        if (a[i] != b[i]) return false;
    }
    return true;
}

static bool cluster_has_mac(const CrystalCluster& c, const uint8_t mac[6]) {
    for (uint8_t i = 0; i < c.mac_count; i++) {
        if (mac_equal(c.macs[i], mac)) return true;
    }
    return false;
}

static void cluster_add_mac(CrystalCluster& c, const uint8_t mac[6]) {
    if (cluster_has_mac(c, mac)) return;
    if (c.mac_count < MAX_MACS_PER_CLUSTER) {
        memcpy(c.macs[c.mac_count], mac, 6);
        c.mac_count++;
    } else {
        // Keep slot 0 as original anchor and roll newest MAC into last slot
        memcpy(c.macs[MAX_MACS_PER_CLUSTER - 1], mac, 6);
    }
}

// ============================================================================
// QuartzRadarWidget
// ============================================================================

QuartzRadarWidget::QuartzRadarWidget(Rect parent_rect, CrystalCluster* clusters, QuartzRadarView* owner)
    : Widget{parent_rect},
      clusters_{clusters},
      owner_{owner} {
    set_focusable(true);
}

void QuartzRadarWidget::set_state(int selected_idx, int32_t ref_cppm, uint32_t now_tick, int16_t sweep_deg) {
    if (ref_cppm_ != ref_cppm || selected_idx_ != selected_idx) {
        full_redraw_ = true;
    }
    selected_idx_ = selected_idx;
    ref_cppm_ = ref_cppm;
    now_tick_ = now_tick;
    sweep_deg_ = sweep_deg;
    set_dirty();
}

void QuartzRadarWidget::request_full_redraw() {
    full_redraw_ = true;
    set_dirty();
}

void QuartzRadarWidget::polar_xy(int16_t deg, int16_t radius, int16_t& ox, int16_t& oy) const {
    // Compass convention: 0 deg = straight UP (12 o'clock), +90 = right, -90 = left
    const int32_t sx = (static_cast<int32_t>(sin_deg_q14(deg)) * radius) >> 14;
    const int32_t cy = (static_cast<int32_t>(cos_deg_q14(deg)) * radius) >> 14;
    ox = static_cast<int16_t>(RADAR_CX + sx);
    oy = static_cast<int16_t>(RADAR_CY - cy);
}

void QuartzRadarWidget::cluster_xy(const CrystalCluster& c, int16_t& ox, int16_t& oy) const {
    // Map relative crystal offset (-40..+40 ppm) -> (-150..+150 deg), clamped to +/-166 deg
    int32_t rel_cppm = c.cfo_cppm - ref_cppm_;
    if (rel_cppm > 4400) rel_cppm = 4400;
    if (rel_cppm < -4400) rel_cppm = -4400;
    const int16_t deg = static_cast<int16_t>((rel_cppm * 150) / MAX_PPM_SCALE);

    // Map signal level (-30 dBm near -> r=14 px, -95 dBm far -> r=82 px)
    int32_t dbm = c.rssi_dbm;
    if (dbm > -30) dbm = -30;
    if (dbm < -95) dbm = -95;
    const int16_t r = static_cast<int16_t>(14 + ((-30 - dbm) * 68) / 65);

    polar_xy(deg, r, ox, oy);
}

void QuartzRadarWidget::draw_circle_outline(int16_t cx, int16_t cy, int16_t r, Color color) const {
    // Midpoint circle algorithm (8-way symmetry, integer only)
    int16_t x = r;
    int16_t y = 0;
    int16_t err = 1 - r;

    while (x >= y) {
        display.draw_pixel({cx + x, cy + y}, color);
        display.draw_pixel({cx + y, cy + x}, color);
        display.draw_pixel({cx - y, cy + x}, color);
        display.draw_pixel({cx - x, cy + y}, color);
        display.draw_pixel({cx - x, cy - y}, color);
        display.draw_pixel({cx - y, cy - x}, color);
        display.draw_pixel({cx + y, cy - x}, color);
        display.draw_pixel({cx + x, cy - y}, color);
        y++;
        if (err < 0) {
            err += 2 * y + 1;
        } else {
            x--;
            err += 2 * (y - x + 1);
        }
    }
}

void QuartzRadarWidget::draw_grid(Painter& painter, int16_t ox, int16_t oy) const {
    const Color ring_col{0, 72, 24};
    const Color ring_outer{0, 128, 44};
    const Color spoke_col{0, 44, 16};
    const Color tick_col{0, 168, 72};

    const int16_t cx = ox + RADAR_CX;
    const int16_t cy = oy + RADAR_CY;

    // Crosshairs & 30-degree radial spokes (excluding 180 deg bottom legend gap)
    static constexpr int16_t SPOKES[11] = {-150, -120, -90, -60, -30, 0, 30, 60, 90, 120, 150};
    for (int i = 0; i < 11; i++) {
        int16_t px = 0, py = 0;
        polar_xy(SPOKES[i], RADAR_R, px, py);
        display.draw_line({cx, cy}, {ox + px, oy + py}, spoke_col);
    }

    // Concentric signal-strength range rings
    draw_circle_outline(cx, cy, 26, ring_col);
    draw_circle_outline(cx, cy, 50, ring_col);
    draw_circle_outline(cx, cy, 74, ring_col);
    draw_circle_outline(cx, cy, RADAR_R, ring_outer);

    // Center HackRF / Reference marker
    display.fill_rectangle({cx - 1, cy - 1, 3, 3}, Color::dark_cyan());

    // Crystal offset bezel labels (5x8 crisp font)
    const Style tick_style{font::fixed_5x8, Color::black(), tick_col};
    const Style label_style{font::fixed_5x8, Color::black(), Color::dark_grey()};
    painter.draw_string({cx - 8, oy + 4}, tick_style, "0pp");
    painter.draw_string({ox + 6, cy - 42}, tick_style, "-20");
    painter.draw_string({ox + 216, cy - 42}, tick_style, "+20");
    painter.draw_string({ox + 18, cy + 72}, tick_style, "-40");
    painter.draw_string({ox + 204, cy + 72}, tick_style, "+40");
    painter.draw_string({cx - 17, cy + 89}, label_style, "QUARTZ");
}

void QuartzRadarWidget::paint(Painter& painter) {
    const Rect sr = screen_rect();
    const int16_t ox = sr.left();
    const int16_t oy = sr.top();
    const int16_t cx = ox + RADAR_CX;
    const int16_t cy = oy + RADAR_CY;

    if (full_redraw_) {
        painter.fill_rectangle(sr, Color::black());
        // Thin top & bottom separator lines
        painter.draw_hline({ox, oy}, sr.width(), Color::dark_cyan());
        painter.draw_hline({ox, oy + sr.height() - 1}, sr.width(), Color::dark_cyan());
        for (size_t i = 0; i < MAX_CLUSTERS; i++) {
            clusters_[i].has_drawn = false;
        }
        prev_sweep_deg_ = -1;
        full_redraw_ = false;
    } else {
        // Erase previous sweep line cleanly without full-screen flicker
        if (prev_sweep_deg_ >= 0) {
            int16_t sx = 0, sy = 0;
            polar_xy(prev_sweep_deg_, RADAR_R - 2, sx, sy);
            display.draw_line({cx, cy}, {ox + sx, oy + sy}, Color::black());
        }
        // Erase any blip whose screen position shifted or became inactive
        for (size_t i = 0; i < MAX_CLUSTERS; i++) {
            auto& c = clusters_[i];
            if (!c.has_drawn) continue;
            if (!c.active) {
                painter.fill_rectangle({ox + c.prev_x - 7, oy + c.prev_y - 7, 15, 15}, Color::black());
                c.has_drawn = false;
            } else {
                int16_t nx = 0, ny = 0;
                cluster_xy(c, nx, ny);
                const int16_t dx = nx - c.prev_x;
                const int16_t dy = ny - c.prev_y;
                if (dx < -1 || dx > 1 || dy < -1 || dy > 1) {
                    painter.fill_rectangle({ox + c.prev_x - 7, oy + c.prev_y - 7, 15, 15}, Color::black());
                    c.has_drawn = false;
                }
            }
        }
    }

    // Focus indicator corner brackets
    const Color focus_col = has_focus() ? Color::yellow() : Color::dark_grey();
    painter.draw_hline({ox + 2, oy + 2}, 8, focus_col);
    painter.draw_vline({ox + 2, oy + 2}, 8, focus_col);
    painter.draw_hline({ox + sr.width() - 10, oy + 2}, 8, focus_col);
    painter.draw_vline({ox + sr.width() - 3, oy + 2}, 8, focus_col);

    // Draw radar grid & rings
    draw_grid(painter, ox, oy);

    // Draw current radar sweep beam
    {
        int16_t sx = 0, sy = 0;
        polar_xy(sweep_deg_, RADAR_R - 2, sx, sy);
        display.draw_line({cx, cy}, {ox + sx, oy + sy}, Color{0, 160, 64});
        prev_sweep_deg_ = sweep_deg_;
    }

    // Draw crystal cluster blips
    for (size_t i = 0; i < MAX_CLUSTERS; i++) {
        auto& c = clusters_[i];
        if (!c.active) continue;

        int16_t bx = 0, by = 0;
        cluster_xy(c, bx, by);
        c.prev_x = bx;
        c.prev_y = by;
        c.has_drawn = true;

        const int16_t sx = ox + bx;
        const int16_t sy = oy + by;
        const uint32_t age = now_tick_ - c.last_seen_tick;

        Color core_col = Color::green();
        if (c.mac_count >= 2) {
            core_col = Color::magenta();
        } else if (c.has_label) {
            core_col = Color::cyan();
        } else if (age > 600) {
            core_col = Color::dark_green();
        }

        // Core blip dot (5x5 rounded square for crisp high-speed rendering)
        painter.fill_rectangle({sx - 2, sy - 1, 5, 3}, core_col);
        painter.fill_rectangle({sx - 1, sy - 2, 3, 5}, core_col);
        display.draw_pixel({sx, sy}, Color::white());

        // Magenta outer halo on MAC-rotation-linked crystal clusters!
        if (c.mac_count >= 2) {
            draw_circle_outline(sx, sy, 5, Color::magenta());
        }

        // Yellow targeting reticle around currently selected crystal
        if (static_cast<int>(i) == selected_idx_) {
            painter.draw_rectangle({sx - 6, sy - 6, 13, 13}, Color::yellow());
        }
    }
}

bool QuartzRadarWidget::on_encoder(const EncoderEvent delta) {
    if (owner_ && delta != 0) {
        owner_->step_selection((delta > 0) ? 1 : -1);
        return true;
    }
    return false;
}

bool QuartzRadarWidget::on_key(const KeyEvent key) {
    if (key == KeyEvent::Right) {
        if (owner_) owner_->step_selection(1);
        return true;
    }
    if (key == KeyEvent::Left) {
        if (owner_) owner_->step_selection(-1);
        return true;
    }
    return false;
}

bool QuartzRadarWidget::on_touch(const TouchEvent event) {
    if (event.type == TouchEvent::Type::Start) {
        focus();
        const Rect sr = screen_rect();
        const int16_t tx = static_cast<int16_t>(event.point.x() - sr.left());
        const int16_t ty = static_cast<int16_t>(event.point.y() - sr.top());

        int best_idx = -1;
        int32_t best_dist2 = 24 * 24;  // 24 px tap radius

        for (size_t i = 0; i < MAX_CLUSTERS; i++) {
            if (!clusters_[i].active) continue;
            int16_t bx = 0, by = 0;
            cluster_xy(clusters_[i], bx, by);
            const int32_t dx = tx - bx;
            const int32_t dy = ty - by;
            const int32_t d2 = dx * dx + dy * dy;
            if (d2 < best_dist2) {
                best_dist2 = d2;
                best_idx = static_cast<int>(i);
            }
        }

        if (best_idx >= 0 && owner_) {
            owner_->select_cluster(best_idx);
        }
        return true;
    }
    return false;
}

// ============================================================================
// QuartzRadarView
// ============================================================================

QuartzRadarView::QuartzRadarView(NavigationView& nav)
    : nav_{nav} {
    baseband::run_prepared_image(portapack::memory::map::m4_code.base());

    add_children({
        &options_channel,
        &field_rf_amp,
        &field_lna,
        &field_vga,
        &options_tol,
        &rssi,
        &channel,
        &button_ref,
        &button_prev,
        &button_next,
        &button_clear,
        &text_summary,
        &radar_widget,
        &text_line1,
        &text_line2,
        &text_line3,
    });

    options_channel.on_change = [this](size_t, int32_t v) {
        if (v == 40) {
            auto_channel_ = true;
            tune_channel(37);
        } else {
            auto_channel_ = false;
            tune_channel(static_cast<uint8_t>(v));
        }
    };

    options_tol.on_change = [this](size_t, int32_t v) {
        tol_cppm_ = v;
        radar_widget.request_full_redraw();
    };

    button_ref.on_select = [this](Button&) {
        toggle_ref();
    };

    button_prev.on_select = [this](Button&) {
        step_selection(-1);
    };

    button_next.on_select = [this](Button&) {
        step_selection(1);
    };

    button_clear.on_select = [this](Button&) {
        clear_clusters();
    };

    options_channel.set_selected_index(0, false);  // Auto hop 37/38/39
    options_tol.set_selected_index(1, false);      // +/- 1.5 ppm

    // Good BLE sensitivity defaults (user can still tune live via top bar)
    receiver_model.set_lna(32);
    receiver_model.set_vga(32);

    tune_channel(37);
    receiver_model.enable();
}

QuartzRadarView::~QuartzRadarView() {
    receiver_model.disable();
    baseband::shutdown();
}

void QuartzRadarView::focus() {
    radar_widget.focus();
}

void QuartzRadarView::tune_channel(uint8_t ch) {
    channel_number_ = ch;
    receiver_model.set_target_frequency(channel_to_freq_hz(ch));
    send_btlerx_channel(ch);
}

void QuartzRadarView::parse_ble_label(const uint8_t* data, uint8_t len, char* out, size_t out_size, bool& found) const {
    if (out_size < 2) return;

    // Scan BLE Advertising Data (AD) structures
    uint8_t pos = 0;
    const char* vendor_hint = nullptr;

    while (pos < len) {
        const uint8_t ad_len = data[pos++];
        if (ad_len == 0 || pos + ad_len > len) break;

        const uint8_t ad_type = data[pos];
        const uint8_t payload_len = static_cast<uint8_t>(ad_len - 1);
        const uint8_t* payload = &data[pos + 1];

        // 0x08 = Shortened Local Name, 0x09 = Complete Local Name (highest priority!)
        if ((ad_type == 0x08 || ad_type == 0x09) && payload_len > 0) {
            size_t n = 0;
            for (uint8_t i = 0; i < payload_len && n + 1 < out_size; i++) {
                const uint8_t ch = payload[i];
                if (ch >= 32 && ch <= 126) {
                    out[n++] = static_cast<char>(ch);
                }
            }
            if (n > 0) {
                out[n] = '\0';
                found = true;
                return;
            }
        }

        // 0xFF = Manufacturer Specific Data
        if (ad_type == 0xFF && payload_len >= 2 && !vendor_hint) {
            const uint16_t cid = static_cast<uint16_t>(payload[0] | (payload[1] << 8));
            if (cid == 0x004C) {
                if (payload_len >= 4 && payload[2] == 0x12 && payload[3] == 0x19) {
                    vendor_hint = "Apple AirTag";
                } else if (payload_len >= 4 && payload[2] == 0x02 && payload[3] == 0x15) {
                    vendor_hint = "iBeacon";
                } else if (payload_len >= 3 && payload[2] == 0x07) {
                    vendor_hint = "AirPods";
                } else {
                    vendor_hint = "Apple BLE";
                }
            } else if (cid == 0x0075) {
                vendor_hint = "Samsung";
            } else if (cid == 0x0006) {
                vendor_hint = "Microsoft";
            } else if (cid == 0x00E0) {
                vendor_hint = "Google";
            } else if (cid == 0x038F) {
                vendor_hint = "Xiaomi";
            } else if (cid == 0x0157) {
                vendor_hint = "Huawei";
            } else if (cid == 0x0087) {
                vendor_hint = "Garmin";
            } else if (cid == 0x0059) {
                vendor_hint = "Nordic";
            }
        }

        // 0x16 = Service Data (16-bit UUID)
        if (ad_type == 0x16 && payload_len >= 2 && !vendor_hint) {
            const uint16_t uuid16 = static_cast<uint16_t>(payload[0] | (payload[1] << 8));
            if (uuid16 == 0xFD59 || uuid16 == 0xFD5A) {
                vendor_hint = "SmartTag";
            } else if (uuid16 == 0xFD84 || uuid16 == 0xFEED) {
                vendor_hint = "Tile";
            } else if (uuid16 == 0xFEAA) {
                vendor_hint = "Eddystone";
            } else if (uuid16 == 0xFE2C) {
                vendor_hint = "FastPair";
            } else if (uuid16 == 0xFCF1) {
                vendor_hint = "Google Find";
            }
        }

        pos = static_cast<uint8_t>(pos + ad_len);
    }

    if (vendor_hint && !found) {
        strncpy(out, vendor_hint, out_size - 1);
        out[out_size - 1] = '\0';
        found = true;
    }
}

void QuartzRadarView::on_ble_packet(const BlePacketData* packet) {
    if (!packet) return;

    // Validate PQRZ baseband CFO metadata trailer in data[32..39]
    if (packet->data[32] != CFO_MAGIC_0 || packet->data[33] != CFO_MAGIC_1) {
        return;
    }

    const uint32_t cfo_u32 = static_cast<uint32_t>(packet->data[34]) |
                             (static_cast<uint32_t>(packet->data[35]) << 8) |
                             (static_cast<uint32_t>(packet->data[36]) << 16) |
                             (static_cast<uint32_t>(packet->data[37]) << 24);
    const int32_t cfo_hz = static_cast<int32_t>(cfo_u32);
    const uint8_t pkt_ch = packet->data[38];

    const int32_t freq_mhz = channel_to_mhz(pkt_ch);
    const int32_t cppm = (cfo_hz * 100) / freq_mhz;

    // Reject impossible outlier spikes (> +/- 80 ppm)
    if (cppm > 8000 || cppm < -8000) {
        return;
    }

    const int32_t rx_gain = static_cast<int32_t>(receiver_model.lna()) +
                            static_cast<int32_t>(receiver_model.vga()) +
                            (receiver_model.rf_amp() ? 14 : 0);
    const int16_t dbm = static_cast<int16_t>(packet->max_dB - rx_gain);

    // 1. Check if this exact MAC is already tracked in a cluster (allow 2.5x tol for thermal drift)
    int match_idx = -1;
    const int32_t mac_tol = (tol_cppm_ * 5) / 2;
    for (size_t i = 0; i < MAX_CLUSTERS; i++) {
        if (!clusters_[i].active) continue;
        if (cluster_has_mac(clusters_[i], packet->macAddress)) {
            int32_t diff = cppm - clusters_[i].cfo_cppm;
            if (diff < 0) diff = -diff;
            if (diff <= mac_tol) {
                match_idx = static_cast<int>(i);
                break;
            }
        }
    }

    // 2. Otherwise cluster by physical quartz crystal offset (links rotated random MACs!)
    if (match_idx < 0) {
        int32_t best_diff = tol_cppm_ + 1;
        for (size_t i = 0; i < MAX_CLUSTERS; i++) {
            if (!clusters_[i].active) continue;
            int32_t diff = cppm - clusters_[i].cfo_cppm;
            if (diff < 0) diff = -diff;
            if (diff <= tol_cppm_ && diff < best_diff) {
                best_diff = diff;
                match_idx = static_cast<int>(i);
            }
        }
    }

    // 3. Allocate a free slot (or evict oldest cluster)
    if (match_idx < 0) {
        uint32_t oldest_tick = 0xFFFFFFFFu;
        int oldest_idx = 0;
        for (size_t i = 0; i < MAX_CLUSTERS; i++) {
            if (!clusters_[i].active) {
                match_idx = static_cast<int>(i);
                break;
            }
            if (clusters_[i].last_seen_tick < oldest_tick) {
                oldest_tick = clusters_[i].last_seen_tick;
                oldest_idx = static_cast<int>(i);
            }
        }
        if (match_idx < 0) {
            match_idx = oldest_idx;
            radar_widget.request_full_redraw();
        }

        auto& c = clusters_[match_idx];
        c = CrystalCluster{};
        c.active = true;
        c.cfo_cppm = cppm;
        c.cfo_jitter_cppm = 0;
        c.last_cfo_hz = cfo_hz;
        c.rssi_dbm = dbm;
        c.pkt_count = 1;
        c.last_seen_tick = tick_count_;
        c.last_channel = pkt_ch;
        cluster_add_mac(c, packet->macAddress);
        parse_ble_label(packet->data, packet->dataLen, c.label, sizeof(c.label), c.has_label);

        if (selected_idx_ < 0) {
            selected_idx_ = match_idx;
        }
    } else {
        auto& c = clusters_[match_idx];
        const int32_t delta = cppm - c.cfo_cppm;
        const int32_t abs_delta = (delta < 0) ? -delta : delta;

        if (c.pkt_count < 8) {
            c.cfo_cppm += delta / static_cast<int32_t>(c.pkt_count + 1);
            c.cfo_jitter_cppm = (c.cfo_jitter_cppm + abs_delta) / 2;
        } else {
            c.cfo_cppm = (c.cfo_cppm * 7 + cppm) / 8;
            c.cfo_jitter_cppm = (c.cfo_jitter_cppm * 7 + abs_delta) / 8;
        }

        c.rssi_dbm = static_cast<int16_t>((c.rssi_dbm * 3 + dbm) / 4);
        c.last_cfo_hz = cfo_hz;
        c.pkt_count++;
        c.last_seen_tick = tick_count_;
        c.last_channel = pkt_ch;
        cluster_add_mac(c, packet->macAddress);
        parse_ble_label(packet->data, packet->dataLen, c.label, sizeof(c.label), c.has_label);
    }

    if (match_idx == selected_idx_) {
        update_inspector();
    }
}

void QuartzRadarView::on_frame_sync() {
    tick_count_++;

    // Auto-hop across BLE advertising channels 37 -> 38 -> 39 every ~400 ms (24 ticks @ 60 Hz)
    if (auto_channel_) {
        if (++hop_divider_ >= 24) {
            hop_divider_ = 0;
            const uint8_t next_ch = (channel_number_ < 39) ? static_cast<uint8_t>(channel_number_ + 1) : 37;
            tune_channel(next_ch);
        }
    }

    // Refresh radar sweep & prune stale clusters at ~6 Hz (every 10 ticks)
    if (++paint_divider_ >= 10) {
        paint_divider_ = 0;
        sweep_deg_ = static_cast<int16_t>((sweep_deg_ + 12) % 360);

        bool pruned = false;
        for (size_t i = 0; i < MAX_CLUSTERS; i++) {
            if (clusters_[i].active && (tick_count_ - clusters_[i].last_seen_tick) > 2700) {
                clusters_[i].active = false;
                pruned = true;
                if (static_cast<int>(i) == selected_idx_) {
                    selected_idx_ = -1;
                }
            }
        }

        if (selected_idx_ < 0) {
            for (size_t i = 0; i < MAX_CLUSTERS; i++) {
                if (clusters_[i].active) {
                    selected_idx_ = static_cast<int>(i);
                    break;
                }
            }
        }

        if (pruned) {
            radar_widget.request_full_redraw();
        }
        radar_widget.set_state(selected_idx_, ref_cppm_, tick_count_, sweep_deg_);
        update_inspector();
    }
}

void QuartzRadarView::step_selection(int delta) {
    int active_count = 0;
    for (size_t i = 0; i < MAX_CLUSTERS; i++) {
        if (clusters_[i].active) active_count++;
    }
    if (active_count == 0) {
        selected_idx_ = -1;
        return;
    }

    int cur = (selected_idx_ < 0) ? 0 : selected_idx_;
    for (size_t step = 0; step < MAX_CLUSTERS; step++) {
        cur = (cur + delta + static_cast<int>(MAX_CLUSTERS)) % static_cast<int>(MAX_CLUSTERS);
        if (clusters_[cur].active) {
            select_cluster(cur);
            return;
        }
    }
}

void QuartzRadarView::select_cluster(int idx) {
    if (idx >= 0 && idx < static_cast<int>(MAX_CLUSTERS) && clusters_[idx].active) {
        selected_idx_ = idx;
        radar_widget.set_state(selected_idx_, ref_cppm_, tick_count_, sweep_deg_);
        update_inspector();
    }
}

void QuartzRadarView::clear_clusters() {
    for (size_t i = 0; i < MAX_CLUSTERS; i++) {
        clusters_[i] = CrystalCluster{};
    }
    selected_idx_ = -1;
    radar_widget.request_full_redraw();
    radar_widget.set_state(selected_idx_, ref_cppm_, tick_count_, sweep_deg_);
    update_inspector();
}

void QuartzRadarView::toggle_ref() {
    if (ref_locked_) {
        ref_locked_ = false;
        ref_cppm_ = 0;
        button_ref.set_text("Ref 0");
    } else if (selected_idx_ >= 0 && clusters_[selected_idx_].active) {
        ref_locked_ = true;
        ref_cppm_ = clusters_[selected_idx_].cfo_cppm;
        button_ref.set_text("Raw");
    }
    radar_widget.set_state(selected_idx_, ref_cppm_, tick_count_, sweep_deg_);
    update_inspector();
}

void QuartzRadarView::update_inspector() {
    int total_crystals = 0;
    int total_macs = 0;
    int sel_rank = 0;

    for (size_t i = 0; i < MAX_CLUSTERS; i++) {
        if (!clusters_[i].active) continue;
        total_crystals++;
        total_macs += clusters_[i].mac_count;
        if (static_cast<int>(i) == selected_idx_) {
            sel_rank = total_crystals;
        }
    }

    text_summary.set(to_string_dec_int(total_crystals) + "X " + to_string_dec_int(total_macs) + "M");

    if (selected_idx_ < 0 || !clusters_[selected_idx_].active) {
        text_line1.set("Scanning BLE Ch" + to_string_dec_uint(channel_number_) + "...");
        text_line2.set("Angle=Crystal  Dist=RSSI");
        text_line3.set(ref_locked_ ? "Ref locked  Turn dial/tap" : "Tap blip or turn dial");
        return;
    }

    const auto& c = clusters_[selected_idx_];

    // Line 1: Rank + Device Label or MAC + Rotation Badge
    std::string line1 = "#" + to_string_dec_int(sel_rank) + "/" + to_string_dec_int(total_crystals) + " ";
    if (c.has_label) {
        line1 += c.label;
    } else {
        char mac_buf[18]{};
        format_mac_str(c.macs[c.mac_count - 1], mac_buf);
        line1 += mac_buf;
    }
    if (c.mac_count >= 2) {
        line1 += " x" + to_string_dec_uint(c.mac_count);
    }
    text_line1.set(line1);

    // Line 2: Relative/Raw Crystal CFO in ppm + raw Hz + last BLE channel
    char ppm_buf[12]{};
    format_signed_tenth(ppm_buf, sizeof(ppm_buf), c.cfo_cppm - ref_cppm_);
    std::string line2 = (ref_locked_ ? "dQ:" : "Q:");
    line2 += ppm_buf;
    line2 += "ppm ";
    line2 += to_string_dec_int(c.last_cfo_hz);
    line2 += "Hz C";
    line2 += to_string_dec_uint(c.last_channel);
    text_line2.set(line2);

    // Line 3: RSSI + Packet count + Jitter/Spread + MAC tail
    char jit_buf[12]{};
    format_signed_tenth(jit_buf, sizeof(jit_buf), c.cfo_jitter_cppm);
    std::string line3 = to_string_dec_int(c.rssi_dbm) + "dB P:" + to_string_dec_uint(c.pkt_count);
    if (c.mac_count >= 2) {
        line3 += " ROT(" + to_string_dec_uint(c.mac_count) + " MACs)";
    } else {
        line3 += " J:" + std::string(jit_buf + 1) + "p";
    }
    text_line3.set(line3);
}

}  // namespace ui::external_app::quartz_radar
