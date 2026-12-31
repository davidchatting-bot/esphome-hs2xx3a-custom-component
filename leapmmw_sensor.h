#include "esphome.h"
#include <string>
#include <sstream>

void publishTarget(std::string idx, float dist, float snr) {
  auto get_sensors = App.get_sensors();
  for(int i = 0; i < get_sensors.size(); i++) {
    std::string name = get_sensors[i]->get_name();
    std::stringstream ptss;
    ptss << idx;
    auto target = "target_" + ptss.str();
    if(name.size() > 10 && name.substr(0, 8) == target) {
      if(name.substr(9, 3) == "dis") {
        get_sensors[i]->publish_state(dist);
      } else if(name.substr(9, 3) == "SNR") {
        get_sensors[i]->publish_state(snr);
      }
    }
  }
};
// Single tracked target, updated once per complete $JYRPO report (one line per target;
// the report ends at the line whose target number equals the target count).
// The track starts on the nearest target, then follows the target nearest to where it
// was, if it moved no more than track_gate_m since the last report. After track_hold
// reports with nothing inside the gate, the track is dropped and restarts on the nearest.
static std::vector<std::pair<float, float>> report_targets;   // (distance, SNR) in this report
static float tracked = NAN, tracked_snr = NAN;
static int track_missed = 0;
static uint32_t last_report_ms = 0;
static bool tracked_cleared = true;
static std::vector<float> tracked_history;   // for the optional median

static void updateTrack() {
  if (report_targets.empty()) return;                     // every target filtered out
  float nearest = NAN, nearest_snr = NAN;                  // to the sensor
  float match = NAN, match_snr = NAN;                      // to the current track
  for (auto &t : report_targets) {
    if (std::isnan(nearest) || t.first < nearest) { nearest = t.first; nearest_snr = t.second; }
    if (!std::isnan(tracked) && (std::isnan(match) || fabsf(t.first - tracked) < fabsf(match - tracked))) {
      match = t.first; match_snr = t.second;
    }
  }
  if (!std::isnan(match) && fabsf(match - tracked) <= id(track_gate_m)) {
    tracked = match; tracked_snr = match_snr; track_missed = 0;
  } else if (!std::isnan(tracked) && ++track_missed < std::max(1, id(track_hold))) {
    return;                                                // keep the track, publish nothing new
  } else {
    tracked = nearest; tracked_snr = nearest_snr; track_missed = 0;   // start a new track
    tracked_history.clear();                               // don't blend two targets in the median
  }
  tracked_history.push_back(tracked);
  while ((int) tracked_history.size() > std::max(1, id(target_median_window))) tracked_history.erase(tracked_history.begin());
  std::vector<float> sorted = tracked_history;
  std::sort(sorted.begin(), sorted.end());
  size_t n = sorted.size();
  float d = (n % 2) ? sorted[n / 2] : (sorted[n / 2 - 1] + sorted[n / 2]) / 2.0f;
  id(tracked_target_distance).publish_state(d);
  id(tracked_target_snr).publish_state(tracked_snr);
  tracked_cleared = false;
}

// Called periodically: no $JYRPO report for a while means no targets (the sensor sends nothing then).
static void expireTrack() {
  if (!tracked_cleared && millis() - last_report_ms > (uint32_t) id(target_timeout_ms)) {
    tracked = NAN; tracked_snr = NAN; track_missed = 0;
    tracked_history.clear();
    id(tracked_target_distance).publish_state(NAN);
    id(tracked_target_snr).publish_state(NAN);
    tracked_cleared = true;
  }
}

static void clearTargets () {
  for(int i = 1 ; i < 9; i++) {
    std::stringstream ctss;
    ctss << i;
    publishTarget(ctss.str(), 0, 0);
  }
}


class leapmmw : public Component, public UARTDevice {
 public:
  leapmmw(UARTComponent *parent) : UARTDevice(parent) {}
  
  void setup() override {
    //
  }

  void publishNumber (std::string sensor, float resp) {
    auto get_numbers = App.get_numbers();
    for(int i = 0; i < get_numbers.size(); i++) {
      std::string name = get_numbers[i]->get_name();
      // if(name.size() > 6 && name == sensor) {
      std::size_t found = name.find(sensor);
      if(name.size() > 6 && found!=std::string::npos) {
        get_numbers[i]->publish_state(resp);
      }
    }
  };

  void publishSwitch(std::string sensor, int state) {
    auto sens = App.get_switches();
    for(int i = 0; i < sens.size(); i++) {
      std::string name = sens[i]->get_name();
      // if(name.size() > 2 && name == sensor) {
      std::size_t found = name.find(sensor);
      if(name.size() > 2 && found!=std::string::npos) {
          sens[i]->publish_state(state);
      }
    }
  };

  void getmmwConf(std::string mmwparam) {
    mmwparam = mmwparam + "\r";
    write_array(std::vector<unsigned char>(mmwparam.begin(), mmwparam.end()));
  }

  int readline(int readch, char *buffer, int len)
  {
    static int pos = 0;
    int rpos;

    if (readch > 0) {
      switch (readch) {
        case '\n': // Ignore new-lines
          break;
        case '\r': // Return on CR
          rpos = pos;
          pos = 0;  // Reset position index ready for next time
          return rpos;
        default:
          if (pos < len-1) {
            buffer[pos++] = readch;
            buffer[pos] = 0;
          }
      }
    }
    // No end of line has been found, so return -1.
    return -1;
  }
  std::string getline;

  void loop() override {
    const int max_line_length = 40;
    static char buffer[max_line_length];

    while (available()) {
      if (id(mmwave_sensor).state == 0 && id(num_targets).state > 0) {
        id(num_targets).publish_state(0);
        clearTargets();
      }
      if(readline(read(), buffer, max_line_length) >= 4) {
        std::string line = buffer;

        if (line.substr(0, 18) == "leapMMW:/>$JYBSS,0" && id(num_targets).state > 0) {
          id(num_targets).publish_state(0);
          clearTargets();
        }
        if (line.substr(0, 6) == "$JYRPO") {
          std::string vline = line.substr(6);
          std::vector<std::string> v;    
          for(int i = 0; i < vline.length(); i++) {
              if(vline[i] == ',') {
                  v.push_back("");
              } else {
                  v.back() += vline[i];
              }
          }
          id(num_targets).publish_state(parse_number<float>(v[0]).value());
          if (id(show_target_stats).state == 1) {
            publishTarget(v[1], parse_number<float>(v[2]).value(), parse_number<float>(v[4]).value());
            // zero null targets
            for(int i = parse_number<int>(v[0]).value() +1 ; i < 9; i++) publishTarget(to_string(i), 0, 0);
          }
          // Collect this report's targets; update the track when the report is complete.
          int total = parse_number<int>(v[0]).value_or(0);
          int idx = parse_number<int>(v[1]).value_or(0);
          float dist = parse_number<float>(v[2]).value_or(NAN);
          float snr = v.size() > 4 ? parse_number<float>(v[4]).value_or(NAN) : NAN;
          if (idx == 1) report_targets.clear();
          if (!std::isnan(dist) && dist > 0 && (std::isnan(snr) || snr >= id(target_min_snr)))
            report_targets.push_back({dist, snr});
          last_report_ms = millis();
          if (idx == total) updateTrack();
        }
        if (line.substr(0, 6) == "$JYRPO" && id(mmwave_sensor).state == 0) {
          publishSwitch("mmwave_sensor", 1);
        }

        // compare last line
        if (line.substr(0, 8) == "Response") {
          // ESP_LOGD("custom", "Found Response - line is: %s", line.c_str());
          // ESP_LOGD("custom", "Found Response - lastline is: %s", getline.c_str());
          
          // leapMMW:/>getSensitivity
          if (getline.substr(0, 24) == "leapMMW:/>getSensitivity" || getline.substr(0, 14) == "getSensitivity") {
            std::string getSensitivity = line.substr(9, 1);
            if (getSensitivity.empty()) {
              ESP_LOGD("custom", "Did not find a value for getSensitivity");
            } else {
              // ESP_LOGD("custom", "The value of getSensitivity is: %f", parse_number<float>(getSensitivity).value());
              publishNumber("sensitivity", parse_number<float>(getSensitivity).value());
            }
          }

          // leapMMW:/>getRange
          if (getline.substr(0, 18) == "leapMMW:/>getRange" || getline.substr(0, 8) == "getRange") {
            std::string getRange = line.substr(15, 4);
            if (getRange.empty()) {
              ESP_LOGD("custom", "Did not find a value for getRange");
            } else {
              ESP_LOGD("custom", "The value of getRange is: %f", parse_number<float>(getRange).value());
              publishNumber("distance", parse_number<float>(getRange).value());
            }
          }

          // leapMMW:/>getLatency
          if (getline.substr(0, 20) == "leapMMW:/>getLatency" || getline.substr(0, 10) == "getLatency") {
            std::string getLatency = line.substr(15, 2);
            if (getLatency.empty()) {
              ESP_LOGD("custom", "Did not find a value for getLatency");
            } else {
              // ESP_LOGD("custom", "The value of getLatency is: %f", parse_number<float>(getLatency).value());
              publishNumber("latency", parse_number<float>(getLatency).value());
            }
          }

          // leapMMW:/>getLedMode
          if (getline.substr(0, 20) == "leapMMW:/>getLedMode" || getline.substr(0, 10) == "getLedMode") {
            std::string getLedMode = line.substr(11, 1);
            if (getLedMode.empty()) {
              ESP_LOGD("custom", "Did not find a value for getLedMode");
            } else {
              int led_state = parse_number<int>(getLedMode).value();
              // ESP_LOGD("custom", "The value of getLedMode is: %i", led_state);
              int setled_state = -1;
              if (led_state == 1) {
                setled_state = 0;
              } else if (led_state == 0) {
                setled_state = 1;
              }
              publishSwitch("led", setled_state);
            }
          }
        }
        if (line.substr(0, 4) == "Done") {
          // ESP_LOGD("custom", "Found Done - line is: %s", line.c_str());
          // ESP_LOGD("custom", "Found Done - lastline is: %s", getline.c_str());
          // leapMMW:/>sensorStop
          if (getline.substr(0, 20) == "leapMMW:/>sensorStop") {
            // ESP_LOGD("custom", "sensorStop completed successfully");
            publishSwitch("mmwave_sensor", 0);
          }

          // leapMMW:/>sensorStart
          if (getline.substr(0, 21) == "leapMMW:/>sensorStart") {
            // ESP_LOGD("custom", "sensorStart completed successfully");
            publishSwitch("mmwave_sensor", 1);
          }
        }
        getline = buffer; 
      }
    }
  }
};
