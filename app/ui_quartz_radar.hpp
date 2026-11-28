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

#ifndef __UI_QUARTZ_RADAR_H__
#define __UI_QUARTZ_RADAR_H__

#include "ui.hpp"
#include "ui_navigation.hpp"
#include "ui_receiver.hpp"
#include "radio_state.hpp"
#include "message.hpp"

#include <cstdint>
#include <functional>

namespace ui::external_app::quartz_radar {

static constexpr size_t MAX_CLUSTERS = 24;
static constexpr size_t MAX_MACS_PER_CLUSTER = 6;

// Magic bytes written by proc_quartz_ble into BlePacketData::data[32..39]
static constexpr uint8_t CFO_MAGIC_0 = 0x51;  // 'Q'
static constexpr uint8_t CFO_MAGIC_1 = 0x52;  // 'R'

struct CrystalCluster {
    bool active{false};
    int32_t cfo_cppm{0};        // EMA-smoothed crystal offset in 0.01 ppm units
    int32_t cfo_jitter_cppm{0}; // EMA-smoothed |delta| jitter in 0.01 ppm units
    int32_t last_cfo_hz{0};     // Last raw CFO in Hz
    int16_t rssi_dbm{-90};      // EMA-smoothed signal level in dBm
    uint32_t pkt_count{0};
    uint32_t last_seen_tick{0};
    uint8_t last_channel{37};
    uint8_t mac_count{0};
    uint8_t macs[MAX_MACS_PER_CLUSTER][6]{};
    char label[18]{};
    bool has_label{false};
    bool has_drawn{false};
    int16_t prev_x{0};
    int16_t prev_y{0};
};

class QuartzRadarView;

class QuartzRadarWidget : public Widget {
   public:
    QuartzRadarWidget(Rect parent_rect, CrystalCluster* clusters, QuartzRadarView* owner);

    QuartzRadarWidget(const QuartzRadarWidget&) = delete;
    QuartzRadarWidget& operator=(const QuartzRadarWidget&) = delete;

    void paint(Painter& painter) override;
    bool on_encoder(const EncoderEvent delta) override;
    bool on_key(const KeyEvent key) override;
    bool on_touch(const TouchEvent event) override;

    void set_state(int selected_idx, int32_t ref_cppm, uint32_t now_tick, int16_t sweep_deg);
    void request_full_redraw();

   private:
    static constexpr int16_t RADAR_CX = 120;
    static constexpr int16_t RADAR_CY = 104;
    static constexpr int16_t RADAR_R = 88;
    static constexpr int32_t MAX_PPM_SCALE = 4000;  // +/- 40.00 ppm across +/- 150 deg

    CrystalCluster* clusters_{nullptr};
    QuartzRadarView* owner_{nullptr};
    int selected_idx_{-1};
    int32_t ref_cppm_{0};
    uint32_t now_tick_{0};
    int16_t sweep_deg_{0};
    int16_t prev_sweep_deg_{-1};
    bool full_redraw_{true};

    void polar_xy(int16_t deg, int16_t radius, int16_t& ox, int16_t& oy) const;
    void cluster_xy(const CrystalCluster& c, int16_t& ox, int16_t& oy) const;
    void draw_circle_outline(int16_t cx, int16_t cy, int16_t r, Color color) const;
    void draw_grid(Painter& painter, int16_t ox, int16_t oy) const;
};

class QuartzRadarView : public View {
   public:
    QuartzRadarView(NavigationView& nav);
    ~QuartzRadarView();

    void focus() override;
    std::string title() const override { return "Quartz Radar"; };

    void step_selection(int delta);
    void select_cluster(int idx);

   private:
    NavigationView& nav_;

    RxRadioState radio_state_{
        2402000000 /* frequency */,
        4000000 /* bandwidth */,
        4000000 /* sampling rate */,
        ReceiverModel::Mode::WidebandFMAudio};

    CrystalCluster clusters_[MAX_CLUSTERS]{};
    int selected_idx_{-1};
    int32_t ref_cppm_{0};
    bool ref_locked_{false};
    int32_t tol_cppm_{150};  // +/- 1.50 ppm clustering tolerance
    uint8_t channel_number_{37};
    bool auto_channel_{true};
    uint32_t tick_count_{0};
    uint8_t hop_divider_{0};
    uint8_t paint_divider_{0};
    int16_t sweep_deg_{0};

    // Row 0 (y = 0..15): Channel, RF gains, cluster tolerance, live RF bars
    OptionsField options_channel{
        {0, 0},
        5,
        {{"Auto ", 40},
         {"Ch.37", 37},
         {"Ch.38", 38},
         {"Ch.39", 39}}};

    RFAmpField field_rf_amp{
        {42, 0}};

    LNAGainField field_lna{
        {60, 0}};

    VGAGainField field_vga{
        {86, 0}};

    OptionsField options_tol{
        {114, 0},
        5,
        {{"1.0p ", 100},
         {"1.5p ", 150},
         {"2.5p ", 250},
         {"4.0p ", 400}}};

    RSSI rssi{
        {162, 2, 76, 4}};

    Channel channel{
        {162, 8, 76, 4}};

    // Row 1 (y = 18..33): Reference lock, target stepping, clear, live count
    Button button_ref{
        {2, 18, 52, 16},
        "Ref 0"};

    Button button_prev{
        {58, 18, 24, 16},
        "<"};

    Button button_next{
        {86, 18, 24, 16},
        ">"};

    Button button_clear{
        {114, 18, 44, 16},
        "Clr"};

    Text text_summary{
        {162, 18, 76, 16},
        "0X 0M"};

    // Center (y = 36..243): 240x208 polar quartz crystal radar scope
    QuartzRadarWidget radar_widget{
        {0, 36, 240, 208},
        clusters_,
        this};

    // Bottom inspector (y = 248..303): 3 lines of target telemetry
    Text text_line1{
        {4, 250, 232, 16},
        "Scanning BLE 37/38/39..."};

    Text text_line2{
        {4, 268, 232, 16},
        "Angle=Crystal  Dist=RSSI"};

    Text text_line3{
        {4, 286, 232, 16},
        "Turn dial or tap a blip"};

    MessageHandlerRegistration message_handler_packet{
        Message::ID::BlePacket,
        [this](Message* const p) {
            const auto message = static_cast<const BLEPacketMessage*>(p);
            this->on_ble_packet(message->packet);
        }};

    MessageHandlerRegistration message_handler_frame_sync{
        Message::ID::DisplayFrameSync,
        [this](const Message* const) {
            this->on_frame_sync();
        }};

    void tune_channel(uint8_t ch);
    void on_ble_packet(const BlePacketData* packet);
    void on_frame_sync();
    void clear_clusters();
    void toggle_ref();
    void update_inspector();
    void parse_ble_label(const uint8_t* data, uint8_t len, char* out, size_t out_size, bool& found) const;
};

}  // namespace ui::external_app::quartz_radar

#endif /*__UI_QUARTZ_RADAR_H__*/
