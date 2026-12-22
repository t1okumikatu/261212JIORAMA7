// ChargePanel_S3_D0D1   じおらまステーション・充電基板専用の単一スケッチ
// ボード XIAO_ESP32S3 / Arduino-ESP32 3.x / Adafruit INA219 (success() 対応版)
// このファイルだけを同名の新しいフォルダーに置き、まず「検証」を実行してください。
// 配線を確認してから使用してください。起動時に両出力がON、給電解除で列車が動く場合があります。
// CASE4、Train1、Train2には書き込まないでください。APの設定を含むため、外部に公開しないでください。
// 充電基板のWi-Fi接続後   http://192.168.4.1/charge    設定は /charge/settings
#include <Arduino.h>
#include <Preferences.h>
#include <esp_system.h>
#include <stdint.h>
#include <string.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_INA219.h>
#include <esp_now.h>
#include <WiFi.h>
#include <WebServer.h>

// --- XIAO ESP32S3（充電基板専用）---
// U1=D0 (GPIO1) / U2（基板U3）=D1 (GPIO2) / INA219 SDA=D4 (GPIO5) / SCL=D5 (GPIO6)
// Train2も同じチップなので、USBの抜き差しで充電基板のポートを必ず確認してください。
#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "ChargePanel_S3_D0D1: select XIAO_ESP32S3 for the charging board."
#endif
#define SDA_PIN 5
#define SCL_PIN 6
#define CHARGE_EN_1_PIN 1  // U1（21番） HIGH=ON
#define CHARGE_EN_2_PIN 2  // U2（31番、基板表記 U3） HIGH=ON

// --- INA219 I2C アドレス設定 (2台分) ---
#define INA219_ADDR_ST1 0x40  // ST1 (U1)
#define INA219_ADDR_ST2 0x41  // ST2 (U3)

// --- Wi-Fiアクセスポイント設定 ---
const char* ap_ssid     = "Train-2DAICharge-Monitor";
const char* ap_password = "SET_YOUR_PASSWORD";
IPAddress local_ip(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

// --- 閾値設定 (実測環境に合わせて適宜調整してください) ---
const float DISPLAY_START_THRESHOLD_MA = 200.0;
const float LEAVE_THRESHOLD_MA         = 150.0;

// --- 充電・推測用定数 ---
const float WIRELESS_EFFICIENCY = 0.85;
const float CHG_IC_EFFICIENCY   = 0.90;
const float BAT_INTERNAL_RES    = 0.05;

// --- ESP-NOW 送信先の列車MACアドレス ---
uint8_t trainMacAddress[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// 列車・ステーション間でやり取りするメッセージ構造体
struct __attribute__((packed)) CombinedPayload {
  uint8_t header;       // data[0]  (99)
  uint8_t train1_speed; // data[1]
  uint8_t fb_light3;    // data[2]
  uint8_t train2_speed; // data[3]
  uint8_t fb_light4;    // data[4]
  uint8_t train3_speed; // data[5]
  uint8_t data5_light;  // data[6]
  uint8_t train4_speed; // data[7]
  uint8_t data6_light;  // data[8]
  uint8_t train1_poji;  // data[9]
  uint8_t train2_poji;  // data[10]
  uint8_t train3_poji;  // data[11]
  uint8_t train4_poji;  // data[12]
  uint8_t Data5_SIn;    // data[13]
  uint8_t Data6_SOut;   // data[14]
  uint8_t Data7_Sub;    // data[15]
  uint8_t Data8_Main;   // data[16]
  uint8_t ctr;          // data[17]
  uint8_t startbutton;  // data[18]
  uint8_t data88;       // data[19]  (88:電圧, 85:電流, etc)
  float voltage;
};

CombinedPayload incomingPack;
CombinedPayload stationData;

// 各データ保持用変数
float lastKnownVoltage = 0.0;
float lastKnownDelay = 0.0;
float lastKnownCurrent = 0.0;
float lastKnownVoltage2 = 0.0;
float lastKnownCurrent2 = 0.0;
uint8_t train2Signal = 0; // 0:なし, 1:赤, 2:黄, 3:緑

// #1(U1), #2(U3) 充電出力のON/OFF状態（初期値: ON）
bool chargeEnabled0 = true;
bool chargeEnabled1 = true;

Adafruit_INA219 ina219_1(INA219_ADDR_ST1);
Adafruit_INA219 ina219_2(INA219_ADDR_ST2);

WebServer server(80);

enum ChargeState { STATE_IDLE, STATE_CHARGING, STATE_COMPLETE };

struct StationData {
  ChargeState state = STATE_IDLE;
  unsigned long completeTimer = 0;
  float busVoltage = 0.0;
  float displaymA = 0.0;
  float powerMW = 0.0;
  String est_charge_phase = "⚪ 未接続 / 待機中";
};

StationData stData0;
StationData stData1;

// 関数宣言
static_assert(sizeof(CombinedPayload)==24,"Unexpected ESP-NOW payload layout");
void applyChargePinState(int id);
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len);
void estimateBatteryStatus(int id, StationData &sd, float raw_current_mA, float power_mW);
void handleRoot();
void handleData();
void setup();
void processStation(int id, StationData &sd, Adafruit_INA219 &ina);
void loop();
void sendCommandToTrain(uint8_t station_id, uint8_t cmd, float v, float i);

void applyChargePinState(int id) {
  if (id == 0) {
    digitalWrite(CHARGE_EN_1_PIN, chargeEnabled0 ? HIGH : LOW);
  } else {
    digitalWrite(CHARGE_EN_2_PIN, chargeEnabled1 ? HIGH : LOW);
  }
}

namespace chargepanel {
constexpr uint16_t InitialCV = 360;    // 3.60 V
constexpr uint16_t MinimumCV = 300;
constexpr uint16_t MaximumCV = 419;
constexpr uint32_t VoltageMaxAgeMs = 75000;  // T2 sends alternating V and mA reports.
constexpr uint32_t PositionMaxAgeMs = 2000;

enum class Decision : uint8_t { Unknown=0, Need=1, Skip=2 };
struct Sample {
  uint16_t mV = 0;
  uint32_t timeMs = 0;
  bool valid = false;
  void update(float volts, uint32_t now) {
    valid = isfinite(volts) && volts >= 2.0f && volts <= 4.5f;
    mV = valid ? static_cast<uint16_t>(lroundf(volts*1000.0f)) : 0;
    timeMs = now;
  }
  bool fresh(uint32_t now) const {return valid && uint32_t(now-timeMs) <= VoltageMaxAgeMs;}
  Decision compare(uint16_t limitCV, uint32_t now) const {
    if(!fresh(now)) return Decision::Unknown;
    return mV <= uint32_t(limitCV)*10U ? Decision::Need : Decision::Skip;
  }
};
// Only accept canonical decimal parameters. A malformed field must never select U1.
inline bool parseUnsigned(const char *p, uint32_t& output);
inline bool parseUnsigned(const char *p, uint32_t& output) {
  if(!p || !*p || (p[0]=='0' && p[1])) return false;
  uint32_t n=0;
  while(*p) {
    if(*p<'0'||*p>'9') return false;
    const uint32_t digit=uint32_t(*p++ - '0');
    if(n > (UINT32_MAX-digit)/10U) return false;
    n=n*10U+digit;
  }
  output=n;
  return true;
}
enum class Action:uint8_t { Reject, U1, U2, SetLimit };
inline Action validate(const char* name, const char* input, uint32_t& value);
inline Action validate(const char* name, const char* input, uint32_t& value) {
  if(!parseUnsigned(input,value)) return Action::Reject;
  if(!strcmp(name,"threshold") && value>=MinimumCV && value<=MaximumCV) return Action::SetLimit;
  if(value<=1){
    if(!strcmp(name,"U1")) return Action::U1;
    if(!strcmp(name,"U2")) return Action::U2;
  }
  return Action::Reject;
}
}

namespace chargepanel {
// Timers use wrap-safe subtraction. All time values are in milliseconds.
// A single versioned record is saved for the two coils. No pin state is persisted.
struct Settings {
  uint16_t format=1;
  uint16_t cv=InitialCV, startMA=400, stopSec=2, endMA[2]={200,200}, endSec[2]={5,5};
  bool valid() const {
    return format==1&&cv>=MinimumCV&&cv<=MaximumCV&&
           startMA>=200&&startMA<=1000&&stopSec>=1&&stopSec<=30&&
           validEnd(0)&&validEnd(1);
  }
  bool validEnd(int train) const {
    return endMA[train]>150&&endMA[train]<=500&&endMA[train]<startMA&&
           endSec[train]>=1&&endSec[train]<=60;
  }
};
static_assert(sizeof(Settings)==16,"settings format");
constexpr uint32_t ClearMs=500;
struct Trains {
  Sample volts[2];
  uint8_t pos[2]={0,0}, speed[2]={0,0}, in=0,out=0,signal=0;
  uint32_t stamp=0,signalAt=0;
  bool seen=false;
  bool fresh(uint32_t now) const {return seen && uint32_t(now-stamp)<=PositionMaxAgeMs;}
  int owner(int lane,uint32_t now) const {
    if(!fresh(now)) return -1;
    const uint8_t mark=lane?31:21;
    const bool a=pos[0]==mark, b=pos[1]==mark;
    return a==b?-1:(a?0:1);
  }
};
enum class Phase:uint8_t { Ready, Contact, Released, Off };
enum class Change:uint8_t { None, Skip, Complete, Rearm };
struct Channel {
  Phase phase=Phase::Ready;
  int car=-1;
  uint32_t since=0, clearSince=0;
  bool clearing=false, validContact=false;
  Settings active;
  uint16_t snapshotMV=0;
  uint32_t lowSince=0;
  bool lowContact=false;
  uint32_t holdMs() const {return 1000UL*active.stopSec;}
  Decision decision=Decision::Unknown;
  Change cause=Change::None;
  uint16_t endCurrent() const {return car>=0 ? active.endMA[car] : 0;}
  uint16_t endTime() const {return car>=0 ? active.endSec[car] : 0;}
  bool enabled() const {return phase==Phase::Ready||phase==Phase::Contact;}
  bool mayTurnOff(int lane,const Trains& data,uint32_t now) const {
    if(phase==Phase::Contact)return uint32_t(now-since)>=holdMs();
    if(lowContact)return uint32_t(now-lowSince)>=holdMs();
    const int mark=lane?31:21;
    return data.fresh(now)&&data.pos[0]!=mark&&data.pos[1]!=mark;
  }
  bool set(bool on,int lane,const Trains& data,uint32_t now){
    if(enabled()==on)return true;
    if(!on&&!mayTurnOff(lane,data,now))return false;
    if(!on && (phase==Phase::Contact||lowContact)){
      phase=Phase::Released;cause=Change::None;clearing=false;return true;
    }
    *this=Channel();
    if(!on)phase=Phase::Off;
    return true;
  }
  Change tick(int lane,const Trains& data,uint32_t now,bool currentOK,float ma,
              bool complete,const Settings& settings){
    const int id=data.owner(lane,now);
    if(phase==Phase::Off){
      // Manual OFF lasts until another train reaches the approach sensor.
      if(id<0)return Change::None;
      *this=Channel();
      return Change::Rearm;
    }
    if(phase==Phase::Released){
      // Never apply 5 V again to the train that has just rebooted on this pad.
      if(car<0||!data.fresh(now)||data.pos[car]!=(lane?32:22)){
        clearing=false;return Change::None;
      }
      if(!clearing){clearing=true;clearSince=now;return Change::None;}
      if(uint32_t(now-clearSince)<ClearMs)return Change::None;
      *this=Channel();return Change::Rearm;
    }
    if(phase==Phase::Ready){
      if(!currentOK||ma<settings.startMA){
        // Current below the configured detection level never triggers automatic release.
        if(currentOK&&ma>=150.0f&&id>=0){
          if(!lowContact||car!=id){car=id;active=settings;lowSince=now;lowContact=true;}
        }else {lowContact=false;car=-1;}
        return Change::None;
      }
      car=id;phase=Phase::Contact;since=now;active=settings;lowContact=false;
      if(id>=0){
        decision=data.volts[id].compare(active.cv,now);
        if(decision!=Decision::Unknown)snapshotMV=data.volts[id].mV;
        validContact=decision!=Decision::Unknown;
      }
      return Change::None;
    }
    if(!currentOK||ma<150.0f||id!=car||id<0)validContact=false;
    if(!validContact||uint32_t(now-since)<holdMs())return Change::None;
    if(decision==Decision::Skip)cause=Change::Skip;
    else if(decision==Decision::Need&&complete)cause=Change::Complete;
    else return Change::None;
    phase=Phase::Released;
    return cause;
  }
};
}

static const char CHARGE_SCREEN[] PROGMEM = 
  "<!doctype html>\n"
  "<html lang=\"ja\">\n"
  "<head>\n"
  "<meta charset=\"utf-8\">\n"
  "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
  "<meta name=\"color-scheme\" content=\"dark\">\n"
  "<meta name=\"theme-color\" content=\"#0e1218\">\n"
  "<meta http-equiv=\"Content-Security-Policy\" content=\"default-src 'self'; connect-src 'self'; script-src 'self' 'unsafe-inline'; img-src 'self' data:; font-src 'self'; style-src 'sel"
  "f' 'unsafe-inline'; object-src 'none'; base-uri 'none'; form-action 'none'\">\n"
  "<title>じおらまステーション｜充電操作・運行モニター</title>\n"
  "<style>:root{\n"
  " color-scheme:dark;--bg:#0e1116;--card:#181e26;--line:#303945;--fg:#edf2f8;--muted:#a4b1c0;--lime:#b0f46a;--cyan:#55c6ff;--orange:#ffae52;--sub:#202832;\n"
  " font-family:Inter,-apple-system,BlinkMacSystemFont,\"Segoe UI\",\"Hiragino Sans\",\"Yu Gothic UI\",\"Meiryo\",\"Noto Sans CJK JP\",sans-serif;\n"
  " color:var(--fg);background:var(--bg);font-synthesis:none;line-height:1.55;font-weight:500;font-size:100%\n"
  "}\n"
  "*{box-sizing:border-box}\n"
  "body,h1,h2,h3,ol,p{margin:0}\n"
  "button,select,input{font:inherit;cursor:pointer;color:inherit;touch-action:manipulation}\n"
  "button,select{font-weight:600;border:1px solid #3b4553;border-radius:9px;min-height:42px;background:#242c37;padding:0 15px;transition:background .15s,border-color .15s;white-space:"
  "nowrap}\n"
  "button{display:inline-flex;align-items:center;justify-content:center;gap:8px}\n"
  "select{appearance:none;background:#202732 url(\"data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' width='16' height='16' viewBox='0 0 16 16'%3E%3Cpath d='m3 6 5 5 5-5' fi"
  "ll='none' stroke='%23b8c3d0' stroke-width='1.7' stroke-linecap='round' stroke-linejoin='round'/%3E%3C/svg%3E\") no-repeat right 12px center;padding:0 36px 0 12px;font-size:.9375rem}"
  "\n"
  "option{color:var(--fg);background:var(--card)}\n"
  "option:disabled{color:#8994a4}\n"
  "button:disabled{opacity:.55;cursor:default}\n"
  "button:active:not(:disabled){transform:translateY(1px)}\n"
  "button:focus-visible,select:focus-visible,input:focus-visible{outline:3px solid #c5ecff;outline-offset:3px}\n"
  ".ic{width:20px;height:20px;fill:none;stroke:currentColor;stroke-width:1.8;stroke-linecap:round;stroke-linejoin:round;flex-shrink:0}\n"
  ".wrap{width:min(1440px,94%);margin:0 auto}\n"
  "header{border-bottom:1px solid #2a323b;background:#12161d}\n"
  ".mast,.name,.utility,.bar,.line,h2,h3,.offline,.speed,.toolbar,.readout,.mode,.counter,.battery,.switch,.scenario{display:flex;align-items:center}\n"
  ".mast,.line{justify-content:space-between}\n"
  ".mast{min-height:78px;gap:15px}\n"
  ".name{gap:12px}\n"
  "h1{font-size:1.46rem;letter-spacing:.025em;line-height:1.25;font-weight:730}\n"
  ".subtitle{padding-left:18px;margin-left:6px;font-size:.94rem;letter-spacing:.035em;color:#b3becc;border-left:1px solid #3e4856}\n"
  ".utility{gap:23px}\n"
  ".offline{color:var(--muted);font-size:.875rem;gap:8px}\n"
  "#help{background:transparent;color:#d4dce6;font-size:.875rem;min-height:38px;gap:9px}\n"
  "#help svg{width:17px}\n"
  "main.wrap{display:grid;grid-template-columns:minmax(0,1fr) clamp(365px,30vw,433px);grid-template-rows:auto 1fr;grid-template-areas:\"display aside\" \"history aside\";gap:20px;align-it"
  "ems:start;padding:26px 0 38px}\n"
  ".panel{background:var(--card);border:1px solid var(--line);border-radius:16px;overflow:hidden;min-width:0;box-shadow:0 3px 8px #0000000b}\n"
  ".bar{min-height:60px;border-bottom:1px solid var(--line);gap:14px;padding:0 22px}\n"
  "h2{font-size:1.125rem;letter-spacing:.025em;font-weight:700;gap:10px;white-space:nowrap}\n"
  "h2 .ic{color:#b0bdce;width:21px;height:21px}\n"
  ".display{grid-area:display;width:100%}\n"
  ".display .bar{min-height:71px}\n"
  ".display h2 .ic{color:var(--lime);width:23px;height:23px}\n"
  ".mode,.state{gap:7px;font-size:.875rem;font-weight:600;color:#c2ccda;white-space:nowrap}\n"
  ".mode:before{content:'';width:8px;height:8px;border-radius:50%;background:#98a7ba}\n"
  ".mode.running,.active{color:var(--lime)}\n"
  ".mode.running:before{background:var(--lime);box-shadow:0 0 9px #a8ef6280}\n"
  ".scenario{position:relative;margin-left:auto}\n"
  ".scenario .ic{position:absolute;left:13px;width:18px;pointer-events:none;color:#afbdcd}\n"
  ".scenario select{padding-left:40px;font-weight:550}\n"
  ".drawing{background-color:#11171e;background-image:radial-gradient(#34404f80 .95px,transparent 1px);background-size:18px 18px}\n"
  "#track{width:100%;padding-block:6px}\n"
  "#track svg{display:block;width:100%;height:auto}\n"
  "#track text{text-anchor:middle;dominant-baseline:central}\n"
  ".readout{background:#1f2b26;color:#e1eedf;gap:14px;padding:12px 24px;min-height:57px;font-size:1rem;border-block:1px solid #344437}\n"
  ".readout b{font-size:.875rem;color:var(--lime);padding-right:14px;border-right:1px solid #455642;white-space:nowrap;flex-shrink:0;letter-spacing:.03em}\n"
  ".readout.warn{background:#33291e;color:#ffeccd;border-color:#59442d}\n"
  ".readout.warn b{color:#ffc373;border-color:#6e543a}\n"
  ".toolbar{gap:10px;padding:18px 22px}\n"
  ".toolbar>button{min-height:46px;padding:0 clamp(12px,1.34vw,24px);font-size:.98rem}\n"
  ".toolbar .primary{color:#182309;background:var(--lime);border:1px solid var(--lime);font-weight:740;min-width:136px}\n"
  ".toolbar .primary .ic{width:19px}\n"
  "#step .ic{width:18px}\n"
  "#reset{background:none;color:#c8d2df}\n"
  ".speed{margin-left:auto;gap:12px;color:#afbbca;font-size:.875rem}\n"
  ".seg{display:flex;gap:3px;align-items:center;padding:3px;background:#10161d;border:1px solid #303a47;border-radius:10px}\n"
  ".seg button{background:none;min-height:36px;min-width:43px;padding:0 10px;font-size:.9375rem;border-color:transparent;border-radius:7px;color:#b0bbca}\n"
  ".seg button[aria-pressed=true]{background:#35404e;color:var(--fg);border-color:#485465;box-shadow:0 1px 4px #0004}\n"
  "aside{grid-area:aside;display:grid;gap:20px;min-width:0;align-self:start}\n"
  ".car,.signalBlock{padding:20px 22px}\n"
  ".car+.car{border-top:1px solid var(--line)}\n"
  ".T1{--color:var(--cyan)}\n"
  ".T2{--color:var(--orange)}\n"
  "h3{color:var(--color);gap:7px;font-size:1.32rem;font-weight:750;line-height:1.4}\n"
  ".car .ic{width:22px;height:22px}\n"
  ".state{margin:0 auto 0 10px;font-weight:500}\n"
  ".car select{font-size:.9375rem;min-height:40px;background-color:#141a22;min-width:145px}\n"
  ".battery{gap:8px;margin:17px 0 12px;font-size:.9375rem;white-space:nowrap;cursor:pointer}\n"
  ".battery .ic{width:19px;color:#a3afbe}\n"
  "input[type=range]{flex:1;min-width:45px;width:100%;height:30px;margin:0 4px;appearance:none;background:transparent;--fill:linear-gradient(to right,var(--color) 0 var(--pct),#3b4553"
  " var(--pct) 100%);touch-action:pan-y}\n"
  "input::-webkit-slider-runnable-track{height:6px;border-radius:8px;background:var(--fill)}\n"
  "input::-moz-range-track{height:6px;border-radius:8px;background:var(--fill)}\n"
  "input::-webkit-slider-thumb{appearance:none;width:17px;height:17px;background:var(--color);border-radius:50%;border:2px solid #19202a;margin-top:-5.5px;box-shadow:0 0 0 1px var(--c"
  "olor)}\n"
  "input::-moz-range-thumb{width:15px;height:15px;background:var(--color);border-radius:50%;border:2px solid #19202a;box-shadow:0 0 0 1px var(--color)}\n"
  "output{width:49px;text-align:right;font-size:1.06rem;font-variant-numeric:tabular-nums;font-weight:670}\n"
  ".low{color:#ffbc65}\n"
  ".req{font-size:.9375rem;min-height:37px}\n"
  ".small{color:var(--muted);font-size:.875rem}\n"
  ".req .small{margin:0 10px 0 auto;font-size:.8125rem}\n"
  ".switch{color:#abb7c7;background:none;border:none;gap:10px;min-height:38px;padding:0;font-size:.875rem}\n"
  ".switch i{display:block;position:relative;border-radius:22px;width:45px;height:25px;background:#485361}\n"
  ".switch i:after{content:'';position:absolute;top:4px;left:4px;width:17px;height:17px;background:#e0e6ee;border-radius:50%;transition:transform .12s}\n"
  ".switch[aria-checked=true]{color:var(--lime)}\n"
  ".switch[aria-checked=true] i{background:var(--lime)}\n"
  ".switch[aria-checked=true] i:after{transform:translateX(20px);background:#1b2a11}\n"
  ".switch:disabled{opacity:.82}\n"
  ".signalBlock{padding-bottom:24px}\n"
  ".signalBlock .line{font-size:.9375rem}\n"
  ".detected{color:#ffce65}\n"
  "#signals{margin-top:11px}\n"
  "#signals button{flex:1;min-height:40px;gap:8px}\n"
  "[data-signal=green]{--light:#4be69a}\n"
  "[data-signal=red]{--light:#ff6869}\n"
  "[data-signal=yellow]{--light:#ffd45e}\n"
  "#signals i{width:11px;height:11px;border-radius:50%;background:var(--light);opacity:.72}\n"
  "#signals button[aria-pressed=true]{background:color-mix(in srgb,var(--light) 13%,#141c21);color:var(--light);border-color:color-mix(in srgb,var(--light) 49%,#141c21)}\n"
  "#signals [aria-pressed=true] i{opacity:1;box-shadow:0 0 10px color-mix(in srgb,var(--light) 45%,transparent)}\n"
  ".chargeTitle{margin:22px 0 11px}\n"
  ".chargers{display:grid;grid-template-columns:1fr 1fr;gap:11px}\n"
  ".chargers button{padding:0 12px;gap:6px;min-height:53px;background:#212933}\n"
  ".chargers svg{width:17px;color:#a7b3c3}\n"
  ".chargers span{font-size:.875rem;color:#abb9c9;font-weight:500}\n"
  ".chargers strong{color:#b3becd;font-size:.8125rem;margin-left:auto}\n"
  ".chargers button[aria-pressed=true]{color:#ffdb78;background:#3c3323;border-color:#a78644}\n"
  ".chargers button[aria-pressed=true] :is(svg,strong){color:#ffdb78}\n"
  ".chargers button[aria-pressed=true] svg{fill:currentColor}\n"
  ".history{grid-area:history;align-self:stretch;display:flex;flex-direction:column}\n"
  ".history .bar{min-height:56px}\n"
  ".counter,time{font:500 .875rem/1.4 ui-monospace,\"SFMono-Regular\",Consolas,monospace;color:var(--muted);font-variant-numeric:tabular-nums}\n"
  ".counter{padding-left:14px;border-left:1px solid #414c58}\n"
  "#clear,#dismiss{border:0;background:none;min-height:40px;color:#b6c1cf;gap:6px;padding:0;margin-left:auto;font-size:.875rem}\n"
  "#clear .ic{width:16px}\n"
  "#entries{padding:7px 22px;list-style:none;overflow:auto;min-height:128px;height:0;flex-grow:1;scrollbar-color:#435162 var(--card);scrollbar-width:thin}\n"
  "#entries li{display:flex;gap:15px;align-items:baseline;padding:7px 0;font-size:.9375rem;color:#dce3ec}\n"
  ".tag{min-width:40px;text-align:center;font-size:.8125rem;border-radius:5px;line-height:1.65;color:var(--color);background:color-mix(in srgb,var(--color) 12%,transparent)}\n"
  ".system{--color:#bbc8d6}\n"
  ".empty{color:var(--muted)}\n"
  "dialog{color:var(--fg);width:min(640px,94%);border-radius:17px;padding:0;background:var(--card);border:1px solid #445061;max-height:86dvh;overflow:auto}\n"
  "dialog::backdrop{background:#080b11ba;backdrop-filter:blur(4px)}\n"
  "dialog .bar{position:sticky;top:0;background:var(--card)}\n"
  ".copy{padding:22px 26px;line-height:1.8;color:#d2dce8;overflow-wrap:anywhere}\n"
  ".copy h3{font-size:1.125rem;margin:24px 0 8px;color:white}\n"
  ".copy h3:first-child{margin-top:0}\n"
  ".copy h3.confirmed{color:var(--lime)}\n"
  ".copy h3.assumed{color:#ffce75}\n"
  ".copy p,.copy li{margin:0 0 10px}\n"
  ".copy ul{padding-left:1.4em;margin-top:0}\n"
  ".note{border-top:1px solid var(--line);padding-top:15px;color:#b5c3d2}\n"
  "@media(hover:hover){\n"
  " button:not(.switch):not(:disabled):hover,select:hover,#help:hover,#reset:hover,.chargers button:hover{background-color:#323e4d;border-color:#637387}\n"
  " button.primary:not(:disabled):hover{background:#c5ff8a;border-color:#c5ff8a}\n"
  " #clear:hover,#dismiss:hover{color:white}\n"
  "}\n"
  "@media(max-width:1230px){\n"
  " .wrap{width:96%}\n"
  " main.wrap,aside{gap:15px}\n"
  " main.wrap{grid-template-columns:minmax(0,1fr) 350px;padding-top:18px}\n"
  " .toolbar,.car,.signalBlock,.bar{padding-inline:16px}\n"
  " .toolbar>button{padding-inline:13px}\n"
  " #reset span{display:none}\n"
  " .speed{gap:8px}\n"
  " .car select{font-size:.875rem}\n"
  " .seg button{min-width:39px}\n"
  " .chargers button{padding-inline:8px}\n"
  "}\n"
  "@media(max-width:1060px){\n"
  " .speed>span,.subtitle{display:none}\n"
  " .toolbar{gap:7px}\n"
  " .toolbar .primary{min-width:120px}\n"
  " .bar{gap:11px}\n"
  " .display .bar{min-height:63px}\n"
  " .display .mode{font-size:.8125rem}\n"
  " .utility{gap:14px}\n"
  "}\n"
  "@media(max-width:955px){\n"
  " .wrap{width:94%}\n"
  " main.wrap{display:flex;flex-direction:column;align-items:stretch;padding:18px 0}\n"
  " aside{display:grid;grid-template-columns:1.1fr 1fr;align-self:stretch}\n"
  " .power{min-width:0}\n"
  " .chargers{grid-template-columns:1fr}\n"
  " .chargers button{padding-inline:16px;gap:10px}\n"
  " .mast{min-height:70px}\n"
  " .speed>span,#reset span{display:inline}\n"
  " .history #entries{min-height:175px}\n"
  " .car .state{font-size:.8125rem}\n"
  " .car select{min-width:0;padding-left:9px}\n"
  " .car{padding-inline:14px}\n"
  " .signalBlock{padding-inline:14px}\n"
  " .display .bar{min-height:67px}\n"
  " .toolbar{gap:12px}\n"
  "}\n"
  "@media(max-width:715px){\n"
  " aside{display:flex;flex-direction:column}\n"
  " .chargers{grid-template-columns:1fr 1fr}\n"
  " .chargers button{padding:0 12px;gap:6px}\n"
  " .wide,.offline,#reset span{display:none}\n"
  " .name{gap:8px}\n"
  " .name img{width:32px;height:32px}\n"
  " h1{font-size:1.22rem}\n"
  " .mast{gap:4px;min-height:62px}\n"
  " #help{padding-inline:9px;font-size:.8125rem;gap:6px}\n"
  " .toolbar{gap:8px}\n"
  " .toolbar>button{padding:0 12px}\n"
  " .toolbar .primary{min-width:116px}\n"
  " .car,.signalBlock{padding:18px}\n"
  " .panel{border-radius:13px}\n"
  "}\n"
  "@media(max-width:575px){\n"
  " .wrap{width:95%}\n"
  " main.wrap{padding:12px 0 24px;gap:13px}\n"
  " .bar{min-height:52px;gap:9px;padding-inline:14px}\n"
  " .display .bar{padding:13px 14px;flex-wrap:wrap;justify-content:space-between;row-gap:12px}\n"
  " .display .mode{font-size:.875rem}\n"
  " h2{font-size:1.04rem;gap:8px}\n"
  " .scenario,.scenario select{width:100%}\n"
  " .scenario select{font-size:1rem;min-height:42px}\n"
  " #track{padding:6px 0 0}\n"
  " .readout{gap:10px;padding:10px 13px;min-height:56px;font-size:.94rem;line-height:1.5}\n"
  " .readout b{padding-right:10px;font-size:.8125rem;letter-spacing:0}\n"
  " .toolbar{padding:12px 13px;display:grid;grid-template-columns:1fr 1fr 47px;row-gap:11px}\n"
  " .toolbar>button{padding:0 6px;gap:6px;min-width:0;font-size:.9375rem}\n"
  " .speed{grid-column:1/-1;margin:0;justify-content:space-between;font-size:.875rem;gap:18px}\n"
  " .speed .seg{flex:1}\n"
  " .speed .seg button{flex:1;min-height:34px}\n"
  " .car .state{font-size:.875rem}\n"
  " .car select{font-size:.94rem;min-height:43px}\n"
  " .car,.signalBlock{padding:15px 16px}\n"
  " .battery{margin:12px 0 7px}\n"
  " .switch{min-height:41px}\n"
  " .chargers button{padding:0 10px}\n"
  " #entries{padding:6px 12px}\n"
  " #entries li{gap:8px;font-size:.875rem}\n"
  " .counter,time{font-size:.8125rem}\n"
  " .counter{padding-left:9px}\n"
  " .tag{min-width:34px}\n"
  " .copy{padding:18px}\n"
  " .copy p,.copy li{font-size:.955rem}\n"
  "}\n"
  "@media(max-width:370px){\n"
  " h1{font-size:1.07rem}\n"
  " .name img{width:27px}\n"
  " #help svg{display:none}\n"
  " .toolbar>button{font-size:.875rem;gap:3px}\n"
  " .chargers button{padding-inline:6px;gap:4px}\n"
  " .car,.signalBlock,.toolbar{padding-inline:11px}\n"
  " .car select{font-size:.875rem}\n"
  " .req .small{font-size:.75rem}\n"
  "}\n"
  "\n"
  "/* 大きな文字とタッチ操作を標準にする */\n"
  ":root{font-size:125%;--muted:#bcc9d8}\n"
  ":root.extra{font-size:150%}\n"
  ".wrap{width:min(96%,1680px)}\n"
  ".name img{width:44px;height:44px}\n"
  ".mast{min-height:84px}\n"
  ".utility{gap:14px}\n"
  "#help,#enlarge{min-height:48px;font-size:.9rem}\n"
  "#enlarge{background:#253127;color:var(--lime);border-color:#658249;gap:6px}\n"
  "#enlarge span{font-weight:bold}\n"
  "#enlarge[aria-pressed=true]{background:var(--lime);color:#181f14}\n"
  "main.wrap{grid-template-columns:minmax(0,1fr) clamp(443px,33.8vw,515px);gap:18px;padding-top:20px}\n"
  "aside{gap:18px}\n"
  ".bar{min-height:66px;padding-inline:20px}\n"
  ".display .bar{min-height:76px}\n"
  "h2{font-size:1.13rem}\n"
  "h2 .ic,.display h2 .ic{width:25px;height:25px}\n"
  "select{min-height:49px;font-size:.95rem;font-weight:600}\n"
  ".mode,.state,.small,.req .small,.switch,.readout b,.chargers span,.chargers strong,#clear,.counter,time,.tag,.speed{font-size:.875rem}\n"
  ".state{color:#d6e0eb}\n"
  ".state.active{color:var(--lime)}\n"
  ".toolbar{padding:16px 18px}\n"
  ".toolbar>button{min-height:54px;padding-inline:14px}\n"
  ".speed .seg button{min-height:44px;min-width:51px}\n"
  ".seg button{font-size:.95rem}\n"
  "#signals button{min-height:47px;font-size:.96rem}\n"
  "#signals i{width:14px;height:14px}\n"
  ".chargers button{min-height:60px}\n"
  ".car{padding:17px 20px}\n"
  ".car select{min-height:48px;font-size:.93rem}\n"
  ".car h3{font-size:1.37rem}\n"
  ".car h3 .ic{width:27px;height:27px}\n"
  ".battery,.req,.signalBlock .line{font-size:.975rem}\n"
  ".battery{margin:14px 0 6px}\n"
  ".battery .ic{width:22px}\n"
  ".battery output{width:65px}\n"
  "input[type=range]{height:40px}\n"
  "input::-webkit-slider-thumb{width:22px;height:22px;margin-top:-7px}\n"
  "input::-webkit-slider-runnable-track{height:8px}\n"
  "input::-moz-range-thumb{width:20px;height:20px}\n"
  "input::-moz-range-track{height:8px}\n"
  ".switch{min-height:45px}\n"
  ".switch i{width:55px;height:31px}\n"
  ".switch i:after{width:23px;height:23px}\n"
  ".switch[aria-checked=true] i:after{transform:translateX(24px)}\n"
  ".readout{min-height:65px;font-weight:550}\n"
  ".history .bar{min-height:61px}\n"
  "#entries{min-height:156px}\n"
  ".tag{min-width:48px}\n"
  "#entries li{font-size:.93rem}\n"
  "#dismiss{min-width:46px}\n"
  "#dismiss .ic{height:27px;width:27px}\n"
  ".extra .subtitle{display:none}\n"
  ".extra main.wrap{display:flex;flex-direction:column;align-items:stretch;width:min(96%,1520px)}\n"
  ".extra aside{align-self:stretch;display:grid;grid-template-columns:1.15fr 1fr}\n"
  ".extra #entries{height:260px}\n"
  ".extra .chargers{grid-template-columns:1fr}\n"
  ".extra .chargers button{padding-inline:20px}\n"
  ".extra .toolbar>button{min-height:64px}\n"
  ".extra #track{max-width:1450px;margin:auto}\n"
  "@media(max-width:1350px){\n"
  " .subtitle{display:none}\n"
  " .toolbar>button{padding-inline:12px}\n"
  " .speed>span{display:none}\n"
  " #reset span{display:none}\n"
  "}\n"
  "@media(max-width:1180px){\n"
  " main.wrap{display:flex;flex-direction:column;align-items:stretch}\n"
  " aside{align-self:stretch;display:grid;grid-template-columns:1.1fr 1fr}\n"
  " .chargers{grid-template-columns:1fr}\n"
  " .chargers button{padding-inline:20px}\n"
  " .history #entries{min-height:200px}\n"
  " .extra aside{display:flex;flex-direction:column}\n"
  " .extra .chargers{grid-template-columns:1fr 1fr}\n"
  " .display .mode{font-size:.875rem}\n"
  "}\n"
  "@media(max-width:1010px){\n"
  " .offline{display:none}\n"
  " .extra .display .bar{flex-wrap:wrap;padding:16px;justify-content:space-between}\n"
  " .extra .scenario{width:100%}\n"
  " .extra .scenario select{width:100%;min-height:56px}\n"
  " aside{display:flex;flex-direction:column}\n"
  " .chargers{grid-template-columns:1fr 1fr}\n"
  " .extra .speed{margin-left:auto}\n"
  " .extra .mast{flex-wrap:wrap;padding-block:12px}\n"
  "}\n"
  "@media(max-width:820px){\n"
  " .mast{min-height:76px}\n"
  " h1{font-size:1.22rem}\n"
  " .name img{width:36px;height:36px}\n"
  " .utility{gap:8px}\n"
  " #enlarge,#help{padding-inline:10px}\n"
  " .wide{display:none}\n"
  " .bar{padding-inline:14px}\n"
  " .display .bar{flex-wrap:wrap;padding:14px;justify-content:space-between}\n"
  " .scenario{width:100%}\n"
  " .scenario select{width:100%;font-size:1rem}\n"
  " .toolbar,.extra .toolbar{padding:13px;display:grid;grid-template-columns:1fr 1fr 54px;row-gap:12px}\n"
  " .toolbar>button{padding:0 6px;gap:6px;min-width:0}\n"
  " .speed,.extra .speed{grid-column:1/-1;margin:0;justify-content:space-between;font-size:.92rem;gap:18px}\n"
  " .speed>span{display:inline}\n"
  " .speed .seg{flex:1}\n"
  " .speed .seg button{flex:1;min-height:44px}\n"
  " .extra .drawing{overflow-x:auto}\n"
  " .extra #track{width:100%;min-width:525px}\n"
  " .extra .chargers{grid-template-columns:1fr}\n"
  "}\n"
  "@media(max-width:685px){\n"
  " :root{font-size:118.75%}\n"
  " :root.extra{font-size:137.5%}\n"
  " .mast,.extra .mast{display:flex;flex-direction:column;align-items:stretch;padding-block:11px;gap:10px}\n"
  " .name{justify-content:center}\n"
  " h1{font-size:1.26rem}\n"
  " .utility{justify-content:space-between;padding-inline:5px}\n"
  " #enlarge,#help{flex:auto;min-height:45px;font-size:.9rem}\n"
  " #enlarge{padding-inline:8px}\n"
  " .wide{display:inline}\n"
  " main.wrap,.extra main.wrap{gap:13px;padding-block:12px 24px}\n"
  " h2{font-size:1.06rem}\n"
  " .bar,.history .bar{min-height:56px}\n"
  " .display .bar{row-gap:10px;padding:11px 13px}\n"
  " .readout{padding:12px;gap:10px;font-size:.985rem}\n"
  " .readout b{padding-right:9px}\n"
  " .toolbar,.extra .toolbar{gap:9px;grid-template-columns:1fr 1fr 51px}\n"
  " .toolbar>button{font-size:.94rem}\n"
  " .car,.signalBlock{padding:15px}\n"
  " .car .state{font-size:.88rem}\n"
  " .car select{font-size:.91rem;padding-right:29px;background-position:right 7px center}\n"
  " .car h3{font-size:1.25rem}\n"
  " .chargers button{padding-inline:10px;gap:5px}\n"
  " .chargers span,.chargers strong{font-size:.84rem}\n"
  " .small{font-size:.85rem}\n"
  " .req .small{font-size:.8rem}\n"
  " #signals button{padding-inline:6px}\n"
  " .extra .wide{display:none}\n"
  " .extra .car>.line:first-child{flex-wrap:wrap;gap:9px}\n"
  " .extra .car select{width:100%;font-size:1rem;min-height:52px}\n"
  " .extra .state{margin-left:auto;margin-right:0}\n"
  " .extra .toolbar>button .ic:not(#reset .ic){display:none}\n"
  " .extra .req,.extra .signalBlock .line{flex-wrap:wrap}\n"
  " .extra .req .small{order:3;width:100%}\n"
  " .extra .req .small:empty{display:none}\n"
  " .extra .readout{flex-direction:column;align-items:flex-start;gap:4px}\n"
  " .extra .readout b{border:none}\n"
  " .extra #entries li,.extra .history .bar{flex-wrap:wrap}\n"
  " .extra #entries li span{width:100%}\n"
  " .extra .counter{font-size:.77rem}\n"
  "}\n"
  "@media(max-width:430px){\n"
  " .wide{display:none}\n"
  " .car>.line:first-child{flex-wrap:wrap}\n"
  " .car select{width:100%;font-size:1rem;margin-top:10px}\n"
  " .state{margin:0 0 0 auto}\n"
  " .extra .car select{margin-top:0}\n"
  " .toolbar,.extra .toolbar{padding:11px;gap:7px}\n"
  " .toolbar>button{font-size:.91rem}\n"
  " .toolbar>button:not(#reset) .ic{display:none}\n"
  " .chargers,.extra .chargers{grid-template-columns:1fr}\n"
  " .chargers button{padding-inline:20px;gap:10px;min-height:53px}\n"
  " .extra .mode,.extra .display .mode{font-size:.76rem}\n"
  " .extra .toolbar{grid-template-columns:1fr 1fr 48px;padding-inline:8px}\n"
  " .extra .toolbar>button{font-size:.84rem}\n"
  " .extra #clear .ic{display:none}\n"
  " .extra #signals button{font-size:.88rem;gap:5px}\n"
  " .extra #signals i{width:11px;height:11px}\n"
  " .extra h2{font-size:1rem}\n"
  " .extra .scenario select{font-size:.95rem}\n"
  " .extra .battery .ic{display:none}\n"
  "}\n"
  "@media(max-width:365px){\n"
  " #enlarge,#help{padding-inline:6px}\n"
  " .display .bar,.extra .display .bar{padding-inline:10px}\n"
  " .display h2 .ic,.history h2 .ic,.extra #help .ic{display:none}\n"
  " .readout{flex-direction:column;align-items:flex-start;gap:2px}\n"
  " .readout b{border:none}\n"
  " .req,.signalBlock .line,.history .bar,#entries li{flex-wrap:wrap}\n"
  " .req .small{order:3;width:100%}\n"
  " .toolbar>button,.extra .toolbar>button{font-size:17px}\n"
  " .extra h1{font-size:1.12rem}\n"
  " .battery .ic{display:none}\n"
  " .extra .scenario select{padding-left:12px}\n"
  " .extra .scenario .ic{display:none}\n"
  " .extra .counter{font-size:15px}\n"
  " #entries li span{width:100%}\n"
  "}\n"
  ".mapHint{display:none}\n"
  "@media(max-width:550px){\n"
  " .extra .mapHint{display:flex;align-items:center;justify-content:space-between;gap:6px;flex-wrap:wrap;padding:9px 12px;background:#11171e;font-size:.78rem;color:#c2cfde}\n"
  " .mapHint b{color:var(--light)}\n"
  "}\n"
  ".stationSensors{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));align-items:center;background:#161e27;color:#d3ddea;border-top:1px solid var(--line);padding:12px 0;font-"
  "size:.93rem}\n"
  ".stationSensors>div{display:flex;align-items:center;justify-content:center;gap:12px}\n"
  ".stationSensors>div+div{border-left:1px solid #3c4856}\n"
  ".stationSensors b{color:var(--color,#b6c1cd);font-variant-numeric:tabular-nums}\n"
  ".chargers button{padding-inline:8px;gap:5px}\n"
  ".chargers span{font-size:.83rem}\n"
  ".chargers svg{width:16px}\n"
  "@media(min-width:1181px) and (max-width:1430px){.chargers svg{display:none}}\n"
  "@media(max-width:700px){\n"
  " .stationSensors{padding-block:9px}\n"
  " .stationSensors>div{flex-direction:column;gap:0}\n"
  " .chargers svg{display:none}\n"
  "}\n"
  "@media(max-width:510px){\n"
  " .chargers{grid-template-columns:1fr}\n"
  " .chargers button{padding-inline:17px;gap:10px}\n"
  " .chargers svg{display:block}\n"
  " .chargers span{font-size:.94rem}\n"
  "}\n"
  "@media(max-width:370px){.stationSensors{font-size:.84rem}}\n"
  "\n"
  "/* CASE4 / V13 */\n"
  ".routes,.command,.command>div,#chargeReadings>div,.pixels,.fault,#currentInputs{display:flex;align-items:center}\n"
  ".routes{background:#131a21;padding:10px 21px;justify-content:space-between;gap:7px;color:#b9c7d7;font-size:.88rem;border-bottom:1px solid var(--line)}\n"
  ".routes b{color:var(--lime)}\n"
  ".routes strong{color:#f4f7fa}\n"
  ".routes time{font-size:1em;color:#dde7f2}\n"
  ".command{justify-content:space-between;border-top:1px solid var(--line);padding:11px 18px;gap:10px}\n"
  ".command>div{flex-wrap:wrap;gap:6px 26px}\n"
  ".command span{color:var(--color);font-size:.88rem}\n"
  "#hardStop{color:#ffaeaf;border-color:#804447;background:#39252a;font-size:.9rem;min-height:46px}\n"
  "#hardStop[aria-pressed=true]{background:#8f383d;color:white}\n"
  ".camera{margin-top:14px;border-bottom:1px solid var(--line);padding-bottom:15px}\n"
  ".camera b{color:var(--orange)}\n"
  ".camera strong,.camera p,.fault button,.signalBlock details,#chargeReadings,.chargeTitle .small{font-size:.87rem}\n"
  ".camera strong{color:var(--lime)}\n"
  ".camera .blocked{color:#ffba80}\n"
  ".signalBlock p{margin:7px 0;color:#c0cddd}\n"
  ".signalBlock summary{cursor:pointer;min-height:36px;color:#a3dafa;padding-top:5px}\n"
  ".fault,.pixels,#currentInputs{gap:10px;padding:9px 0}\n"
  ".fault button,.pixels label,#currentInputs label{flex:1}\n"
  ".fault button[aria-pressed=true]{border-color:#ffa69b;color:#ffb6a8}\n"
  ".pixels input,#currentInputs select{display:block;width:100%;min-width:0;font-size:1rem}\n"
  ".pixels input{background:#10161d;border-radius:8px;padding:6px;border:1px solid #526176}\n"
  ".pixels label,#currentInputs label{min-width:0}\n"
  "#applyPixels{width:100%}\n"
  ".signalBlock{padding:16px 17px}\n"
  ".chargeTitle{margin-top:14px;flex-wrap:wrap}\n"
  "#chargeReadings{padding-top:10px}\n"
  "#chargeReadings>div{padding:4px 0;gap:10px;flex-wrap:wrap}\n"
  "#chargeReadings strong{margin-left:auto}\n"
  "#chargeReadings span{color:#c3cedb}\n"
  "#chargeReadings b{color:#ffdb78}\n"
  "#currentInputs select{font-size:.9rem;padding-left:8px}\n"
  ".files{word-break:break-all}\n"
  "#entries{min-height:220px}\n"
  "#entries time{font-size:.81rem}\n"
  "#entries li{gap:10px}\n"
  ".extra .command>div{flex-direction:column;align-items:start}\n"
  "@media(max-width:1390px){\n"
  " .display .bar{padding-inline:14px;gap:10px}\n"
  " .display h2{font-size:1.02rem}\n"
  " .scenario select{font-size:.88rem}\n"
  " .command>div{align-items:flex-start;flex-direction:column}\n"
  "}\n"
  "@media(max-width:820px){\n"
  " .routes{flex-wrap:wrap;padding:9px 13px}\n"
  " .scenario select{font-size:.96rem}\n"
  " .camera .line{flex-wrap:wrap}\n"
  "}\n"
  "@media(max-width:550px){\n"
  " .routes{display:grid;grid-template-columns:auto auto;gap:2px 12px}\n"
  " .routes time{grid-row:1;grid-column:2}\n"
  " .routes time,.routes span:last-of-type{text-align:right}\n"
  " .command{flex-wrap:wrap;padding:12px}\n"
  " #hardStop{width:100%}\n"
  " .command>div{gap:5px}\n"
  " .signalBlock .line{flex-wrap:wrap}\n"
  " #entries time{font-size:.73rem}\n"
  " #entries li{gap:6px;flex-wrap:wrap}\n"
  " #entries li span{width:100%}\n"
  "}\n"
  "#padStatus{padding:9px 14px;color:#ffe291;background:#372e1d;text-align:center;font-weight:700;border-top:1px solid #615537;font-size:1.04rem}\n"
  ".dwellSetting{display:flex;gap:12px;align-items:center;justify-content:space-between;margin:10px 0;padding:12px 0;border-block:1px solid var(--line);font-size:.92rem}\n"
  ".dwellSetting small{display:block;color:#b6c7d7;font-size:.89em}\n"
  ".dwellSetting select{min-height:46px}\n"
  ".limitRow{padding:15px 18px;background:#202b27;border-bottom:1px solid #38473e}\n"
  ".limitRow p{font-size:.85rem;margin:7px 0 0;color:#d3eac2}\n"
  ".limitRow label{color:var(--lime);font-weight:700}\n"
  ".vline{flex-wrap:wrap;gap:6px;margin:0;font-size:.94rem}\n"
  ".car .vline{margin-top:15px}\n"
  ".voltageBox{display:flex;align-items:center;gap:6px}\n"
  ".voltageBox button{width:42px;padding:0;font-size:1.23rem;line-height:1}\n"
  ".voltageBox input{color:var(--color,#e8ffcb);font:inherit;font-size:1.06rem;font-weight:700;text-align:center;min-height:42px;width:4.2em;padding:3px;border:1px solid #576572;backg"
  "round:#10161c;border-radius:7px;font-variant-numeric:tabular-nums;appearance:textfield;cursor:text}\n"
  ".voltageBox input::-webkit-inner-spin-button,.voltageBox input::-webkit-outer-spin-button{appearance:none;margin:0}\n"
  ".voltageBox span{padding-right:3px}\n"
  "#padStatus>div{display:flex;align-items:center;justify-content:center;gap:3px 20px;flex-wrap:wrap}\n"
  "#padStatus>div+div{border-top:1px solid #675738;margin-top:5px;padding-top:5px}\n"
  "#padStatus b{color:var(--color)}\n"
  "#padStatus span{color:#fff6de;font-size:.92rem}\n"
  "@media(max-width:375px){\n"
  " .voltageBox{gap:4px}\n"
  " .voltageBox button{width:39px}\n"
  " .limitRow{padding-inline:12px}\n"
  "}\n"
  "\n"
  ".offline{display:inline-flex;color:#ffdb78;font-weight:700}\n"
  "#preset:disabled,.car select:disabled{opacity:1;color:#dce5f0;-webkit-text-fill-color:#dce5f0;background-image:none;cursor:default;padding-right:12px}\n"
  "#signals button[aria-pressed=true],.switch:disabled{opacity:1}\n"
  "#signals button,#limitBox button,.car input[readonly],input[readonly]{touch-action:manipulation}\n"
  ".car input[readonly]{cursor:default;width:4.8em}\n"
  ".car select{max-width:100%}\n"
  "#mode{margin-left:auto}\n"
  "#powerStatus{font-size:.85rem}\n"
  "#counter{font-size:.82rem}\n"
  "#notice{color:#ffdb78;font-weight:700;font-size:.9rem}\n"
  "#chargeReadings strong{font-size:1rem}\n"
  "#chargeReadings>div{border-bottom:1px solid var(--line);padding:10px 0}\n"
  "#chargeReadings>div>small{width:100%;color:#c3d0df;font-size:1em}\n"
  ".limitRow p{font-size:.86rem}\n"
  "#manual p{line-height:1.8}\n"
  "#entries span{word-break:break-word}\n"
  "#limitBox .voltageBox button{width:45px;height:46px}\n"
  "#readOnly{flex-wrap:wrap;justify-content:space-between;gap:10px}\n"
  "#readOnly span{color:#bfcbdc;font-size:.91rem}\n"
  "#readOnly a,#manual a{color:#a6dcff;font-size:.95rem;text-decoration:underline;text-underline-offset:4px}\n"
  "#readOnly a{padding-block:6px}\n"
  ".chargeTitle{scroll-margin-top:15px}\n"
  ".voltageBox input#limit{width:4.2em}\n"
  ".subtext{color:#b9c7d7;font-size:.87rem}\n"
  "@media(max-width:650px){.offline{display:none}.scenario{width:100%}#preset{width:100%}#mode{white-space:normal}}\n"
  "#openRules{margin-left:auto;color:var(--lime);border-color:#567343;background:#253521;padding:0 12px;font-size:1rem}\n"
  ".endSummary{width:100%;margin-top:12px;justify-content:space-between;font-size:.96rem;color:var(--fg);padding:8px 12px;background:#151c24;flex-wrap:wrap;min-height:46px}\n"
  ".endSummary span{font-weight:650;color:#cbd7e5}\n"
  ".endSummary b{color:var(--cyan)}.T2 .endSummary b{color:var(--orange)}\n"
  "#chargeRules{width:min(930px,96%);max-height:94vh;max-height:94dvh;overscroll-behavior:contain;font-size:1.08rem;background:var(--bg);border:1px solid #455363;box-shadow:0 30px 90p"
  "x #0009;margin:auto;padding:0}\n"
  "#chargeRules::backdrop{background:#080b11cf;backdrop-filter:blur(4px)}\n"
  "#chargeRules .ic{width:26px;height:26px}\n"
  "#chargeRules h2,#chargeRules h3{margin:0;display:flex;align-items:center;gap:10px;color:var(--fg);font-size:1.28rem;line-height:1.35}\n"
  "#chargeRules h3 span{font-size:1.04rem;font-weight:650;color:var(--fg);margin-left:auto}\n"
  ".rulesHead,.ruleFoot{background:#191f28;padding:14px 22px;display:flex;align-items:center;justify-content:space-between;gap:12px;position:sticky;z-index:2}\n"
  ".rulesHead{top:0;border-bottom:1px solid var(--line)}\n"
  ".ruleFoot{bottom:0;border-top:1px solid var(--line);flex-wrap:wrap}\n"
  ".ruleBody{display:grid;gap:16px;padding:20px}\n"
  ".finishGrid,.startGrid{display:grid;gap:16px;grid-template-columns:repeat(2,minmax(0,1fr))}\n"
  ".startGrid{gap:50px}\n"
  ".startCard,.endCard{border:1px solid #3b4757;border-radius:13px;padding:18px 20px 16px;background:#191f28}\n"
  "#chargeRules .startCard h3{color:var(--lime)}\n"
  "#chargeRules .T1 h3{color:var(--cyan)}\n"
  "#chargeRules .T2 h3{color:var(--orange)}\n"
  "#chargeRules p{font-size:1rem;line-height:1.65;color:#c9d4e0;margin:0}\n"
  "#chargeRules .ruleWhy{padding-inline:3px}\n"
  "#chargeRules .setting-row{display:flex;align-items:center;justify-content:space-between;gap:6px;flex-wrap:wrap;margin:15px 0}\n"
  "#chargeRules label{font-size:1.07rem;color:#f0f5fa;font-weight:650}\n"
  "#chargeRules small{display:block;font-size:.9rem;color:#b8c6d7;font-weight:500}\n"
  ".setting-controls{display:flex;align-items:stretch;gap:5px;min-height:50px}\n"
  ".setting-controls>div{display:flex;align-items:center;gap:5px;font-size:1rem;border:1px solid #47566b;border-radius:9px;background:#10151c;padding:0 9px;color:#c7d0dc}\n"
  "#chargeRules input{background:transparent;width:3.25em;min-width:0;text-align:right;color:white;font-size:1.38rem;font-weight:700;padding:0;height:44px;font-variant-numeric:tabular"
  "-nums;border:none;cursor:text;appearance:textfield;-moz-appearance:textfield}\n"
  "#chargeRules input[aria-invalid=true]{color:#ffb48c}\n"
  "#chargeRules input::-webkit-inner-spin-button,#chargeRules input::-webkit-outer-spin-button{appearance:none;margin:0}\n"
  "#chargeRules button{min-height:46px;font-size:1rem}\n"
  "#chargeRules .setting-controls button{padding:0;width:50px;font-size:1.4rem}\n"
  "#chargeRules .example{border-top:1px solid #37404c;padding-top:12px;color:#deebf7}\n"
  "#chargeRules summary{font-size:1rem;cursor:pointer;color:#a9dfff;padding-top:9px}\n"
  "#chargeRules details{margin:0;border:none;padding:0}\n"
  "#chargeRules details .setting-row{max-width:410px}\n"
  "#chargeRules .ruleFoot>div{display:flex;gap:10px;align-items:center}\n"
  "#chargeRules #saveRules{background:var(--lime);color:#121c0b;border-color:var(--lime);font-weight:750;padding:0 22px}\n"
  "#chargeRules #rulesMsg{flex:1 1 270px;font-size:.96rem;color:#c5f499}\n"
  "#chargeRules #rulesMsg.bad{color:#ffbb8c}\n"
  "@media(max-width:815px){\n"
  " .finishGrid,.startGrid{grid-template-columns:1fr;gap:0}.finishGrid{gap:14px}\n"
  " #chargeRules .setting-row{margin:13px 0}\n"
  " .rulesHead,.ruleFoot{padding:12px 15px}.ruleFoot{gap:6px}\n"
  " .ruleFoot>div{margin-left:auto}\n"
  " .ruleBody{padding:12px;gap:12px}\n"
  " #chargeRules{width:min(570px,98%);max-height:97dvh}\n"
  " .startCard,.endCard{padding:15px}\n"
  "}\n"
  "@media(max-width:490px){\n"
  " #chargeRules{font-size:1rem}\n"
  " #chargeRules h2,#chargeRules h3{font-size:1.11rem;gap:6px}\n"
  " #chargeRules .ic{width:21px;height:21px}\n"
  " #chargeRules .setting-controls button{width:43px}\n"
  " #chargeRules input{font-size:1.23rem;width:2.85em}\n"
  " #chargeRules .setting-controls>div{padding:0 6px;gap:4px}\n"
  " #chargeRules label,#chargeRules h3 span{font-size:1rem}\n"
  " #chargeRules .ruleFoot>div{width:100%;display:grid;grid-template-columns:1fr 1fr}\n"
  " #chargeRules button{padding:0 10px}\n"
  " .rulesHead,.ruleFoot{padding:9px 12px}\n"
  " #chargeRules #rulesMsg{font-size:.91rem}\n"
  " .ruleBody{padding:10px}\n"
  " .startCard,.endCard{padding:13px 12px}\n"
  " .setting-controls{min-height:46px;gap:4px}\n"
  " .trains .bar{flex-wrap:wrap;padding-block:8px}\n"
  "}\n"
  "@media(max-width:370px){#chargeRules small{display:inline;margin-left:8px}.setting-controls{width:100%;justify-content:space-between}.setting-controls>div{flex:1;justify-content:ce"
  "nter}.rulesHead h2 svg{display:none}}\n"
  "@media(max-height:550px){.rulesHead,.ruleFoot{position:static}}\n"
  "</style>\n"
  "</head>\n"
  "<body>\n"
  "<svg xmlns=\"http://www.w3.org/2000/svg\" style=\"display:none\" aria-hidden=\"true\">\n"
  " <symbol id=\"train\" viewBox=\"0 0 24 24\"><rect x=\"4\" y=\"3\" width=\"16\" height=\"16\" rx=\"4\"/><path d=\"M4 12h16M12 3v9M8 19l-3 3m11-3 3 3M8 15.5h.6m6.8 0h.6\"/></symbol>\n"
  " <symbol id=\"book\" viewBox=\"0 0 24 24\"><path d=\"M2 5q5-2.4 10 .4Q17 2.6 22 5v15q-5-2.4-10 .4Q7 17.6 2 20zM12 5.4v15\"/></symbol>\n"
  " <symbol id=\"plug\" viewBox=\"0 0 24 24\"><path d=\"m4 20 3-3m-2-6 8 8M6.5 12.5l-1 1a3.5 3.5 0 0 0 5 5l1-1M17 7l3-3m-9 1 8 8M12.5 6.5l1-1a3.5 3.5 0 0 1 5 5l-1 1M9 11l-2 2m6 2-2 2\"/></s"
  "ymbol>\n"
  " <symbol id=\"map\" viewBox=\"0 0 24 24\"><path d=\"M9 18h8a4 4 0 1 0 0-8H7a2.5 2.5 0 0 1 0-5h8\"/><circle cx=\"18\" cy=\"5\" r=\"2.5\"/><circle cx=\"6\" cy=\"18\" r=\"2.5\"/></symbol>\n"
  " <symbol id=\"play\" viewBox=\"0 0 24 24\"><path d=\"M6 4v16l14-8z\" fill=\"currentColor\"/></symbol>\n"
  " <symbol id=\"pause\" viewBox=\"0 0 24 24\"><path d=\"M6 4h3v16H6zm9 0h3v16h-3z\" fill=\"currentColor\"/></symbol>\n"
  " <symbol id=\"icon-step\" viewBox=\"0 0 24 24\"><path d=\"M4 5v14l11-7z\" fill=\"currentColor\"/><path d=\"M19 5v14\" stroke-width=\"2.5\"/></symbol>\n"
  " <symbol id=\"icon-reset\" viewBox=\"0 0 24 24\"><path d=\"M4 10a8 8 0 1 1 1 7M4 4v6h6\"/></symbol>\n"
  " <symbol id=\"controls\" viewBox=\"0 0 24 24\"><path d=\"M3 7h4m6 0h8M3 17h8m6 0h4\"/><circle cx=\"10\" cy=\"7\" r=\"3\"/><circle cx=\"14\" cy=\"17\" r=\"3\"/></symbol>\n"
  " <symbol id=\"bolt\" viewBox=\"0 0 24 24\"><path d=\"M13.5 2 4 14h7l-1 8L20 9h-7z\"/></symbol>\n"
  " <symbol id=\"traffic\" viewBox=\"0 0 24 24\"><rect x=\"2\" y=\"5\" width=\"20\" height=\"11\" rx=\"5\"/><path d=\"M12 16v4M8 20h8M7 10.5h.1m4.9 0h.1m4.9 0h.1\" stroke-width=\"2.7\"/></symbol>\n"
  " <symbol id=\"log\" viewBox=\"0 0 24 24\"><path d=\"M8 6h13M8 12h13M8 18h13M3 6h.3M3 12h.3M3 18h.3\" stroke-width=\"2.2\"/></symbol>\n"
  " <symbol id=\"close\" viewBox=\"0 0 24 24\"><path d=\"M5 5l14 14M5 19 19 5\"/></symbol>\n"
  " <symbol id=\"info\" viewBox=\"0 0 24 24\"><circle cx=\"12\" cy=\"12\" r=\"9.3\"/><path d=\"M12 11v5m0-8h.01\"/></symbol>\n"
  " <symbol id=\"list\" viewBox=\"0 0 24 24\"><path d=\"M12 3 2 8l10 5 10-5L12 3zm-10 9 10 5 10-5M2 16l10 5 10-5\"/></symbol>\n"
  " <symbol id=\"bin\" viewBox=\"0 0 24 24\"><path d=\"M3 6h18M9 6V3h6v3M5 6l1 15h12l1-15M10 10v7m4-7v7\"/></symbol>\n"
  " <symbol id=\"battery\" viewBox=\"0 0 24 24\"><rect x=\"2\" y=\"6\" width=\"18\" height=\"12\" rx=\"2\"/><path d=\"M23 10v4M6 10v4m4-4v4m4-4v4\"/></symbol>\n"
  "</svg>\n"
  "<header>\n"
  " <div class=\"wrap mast\">\n"
  " <div class=\"name\"><img src=\"data:image/svg+xml;base64,PHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA0NCA0NCIgZmlsbD0iI2IwZjQ2YSI+CiA8cGF0aCBkPSJNNiAxMVE2I"
  "DIgMjIgMnQxNiA5djE2cTAgNi02IDZIMTJxLTYgMC02LTZaIi8+CiA8cGF0aCBkPSJNMTEgOWgyMnYxMkgxMXoiIGZpbGw9IiMxMDE2MWIiLz4KIDxwYXRoIGQ9Ik0yMiA5djEyIiBzdHJva2U9IiNiMGY0NmEiIHN0cm9rZS13aWR0aD0iM"
  "i41Ii8+CiA8ZyBmaWxsPSIjMTAxNjFiIj48Y2lyY2xlIGN4PSIxMyIgY3k9IjI2LjUiIHI9IjIuMyIvPjxjaXJjbGUgY3g9IjMxIiBjeT0iMjYuNSIgcj0iMi4zIi8+PC9nPgogPHBhdGggZD0iTTE0IDMyIDcgNDJtMjMtMTAgNyAxME0xM"
  "iAzOGgyMCIgc3Ryb2tlPSIjYjBmNDZhIiBzdHJva2Utd2lkdGg9IjMuNiIvPgo8L3N2Zz4K\" width=\"39\" height=\"39\" alt=\"\"><h1>じおらまステーション</h1><span class=\"subtitle\">充電操作・走行は自動</span></div>\n"
  " <div class=\"utility\"><span class=\"offline\"><svg class=\"ic\"><use href=\"#plug\"/></svg><span id=\"linked\">基板を確認中</span></span><button id=\"enlarge\" aria-pressed=\"false\"><span aria-hidd"
  "en=\"true\">A＋</span><b>特大表示</b></button><button id=\"help\"><svg class=\"ic\"><use href=\"#book\"/></svg><span>使い方<span class=\"wide\">・制御条件</span></span></button></div>\n"
  " </div>\n"
  "</header>\n"
  "<main class=\"wrap\">\n"
  " <section class=\"panel display\" aria-labelledby=\"monitor\">\n"
  "  <div class=\"bar\">\n"
  "   <h2 id=\"monitor\"><svg class=\"ic\"><use href=\"#map\"/></svg>運行モニター</h2>\n"
  "   <div class=\"mode\" id=\"mode\"></div>\n"
  "   <label class=\"scenario\"><svg class=\"ic\"><use href=\"#list\"/></svg><select disabled id=\"preset\" aria-label=\"動作モード\"><option>実機用・充電操作のみ</option></select></label>\n"
  "  </div>\n"
  "  <div class=\"routes\"><b id=\"operation\"></b><span>入口 <strong id=\"inRoute\"></strong></span><span>出口 <strong id=\"outRoute\"></strong></span><time id=\"elapsed\"></time></div>\n"
  "  <div class=\"mapHint\"><b id=\"compactSignal\"></b><span>図は左右に動かせます</span></div>\n"
  "  <div class=\"drawing\">\n"
  "   <div id=\"track\"></div>\n"
  "  </div>\n"
  "  <div class=\"stationSensors\" role=\"group\" aria-label=\"停車位置のセンサー情報\">\n"
  "   <div>21番センサー <b id=\"sensor21\"></b></div>\n"
  "   <div>31番センサー <b id=\"sensor31\"></b></div>\n"
  "  </div>\n"
  "  <div class=\"toolbar\" id=\"readOnly\"><span>CASE4 自動走行・表示専用</span><a href=\"#manage\">充電制御</a><a href=\"/\">従来のモニター</a></div>\n"
  "  <div id=\"padStatus\" hidden></div>\n"
  "  <div class=\"readout\" role=\"status\"><b id=\"what\"></b><span id=\"next\"></span></div>\n"
  "  <div class=\"command\"><div><span id=\"motion0\" class=\"T1\"></span><span id=\"motion1\" class=\"T2\"></span></div></div>\n"
  " </section>\n"
  " <aside>\n"
  "  <section class=\"panel trains\" aria-labelledby=\"trainSettings\">\n"
  "   <div class=\"bar\"><h2 id=\"trainSettings\"><svg class=\"ic\"><use href=\"#controls\"/></svg>列車モニター</h2><button id=\"openRules\" disabled>給電開始・終了</button></div>\n"
  "   <div class=\"limitRow\" id=\"manage\"><div class=\"line vline\"><label for=\"limit\">充電開始電圧</label><div id=\"limitBox\"><div class=\"voltageBox\">\n"
  " <button id=\"minus\" aria-label=\"充電開始電圧を0.01 V下げる\" disabled>−</button>\n"
  " <input type=\"number\" id=\"limit\" min=\"3.00\" max=\"4.19\" step=\"0.01\" inputmode=\"decimal\" aria-label=\"充電開始電圧\" disabled>\n"
  " <span>V</span><button id=\"plus\" aria-label=\"充電開始電圧を0.01 V上げる\" disabled>＋</button>\n"
  " </div></div></div>\n"
  "    <p>共通の判定値です。設定値以下で「充電必要」。</p></div>\n"
  "   <div id=\"trainInputs\">\n"
  " <div class=\"car T1\">\n"
  "  <div class=\"line\"><h3><svg class=\"ic\"><use href=\"#train\"/></svg>T1</h3><span id=\"state1\" class=\"state\">確認中</span><select disabled aria-label=\"T1の位置\"><option id=\"loc1\">未受信</option"
  "></select></div>\n"
  "  <div class=\"line vline\"><span>電池電圧</span><div class=\"voltageBox\"><input readonly aria-label=\"T1の電池電圧\" id=\"volt1\" value=\"―\"><span>V</span></div></div>\n"
  "  <div class=\"battery\"><svg class=\"ic\"><use href=\"#battery\"/></svg><span>受信時刻</span><strong id=\"age1\" style=\"margin-left:auto\">未受信</strong></div>\n"
  "  <div class=\"line req\"><span>充電判定</span><strong id=\"need1\">保留</strong></div>\n"
  "  <button id=\"end1\" class=\"endSummary\" disabled aria-label=\"TRAIN 1の充電終了を設定\"><span>充電終了</span><b>―</b></button>\n"
  " </div>\n"
  " <div class=\"car T2\">\n"
  "  <div class=\"line\"><h3><svg class=\"ic\"><use href=\"#train\"/></svg>T2</h3><span id=\"state2\" class=\"state\">確認中</span><select disabled aria-label=\"T2の位置\"><option id=\"loc2\">未受信</option"
  "></select></div>\n"
  "  <div class=\"line vline\"><span>電池電圧</span><div class=\"voltageBox\"><input readonly aria-label=\"T2の電池電圧\" id=\"volt2\" value=\"―\"><span>V</span></div></div>\n"
  "  <div class=\"battery\"><svg class=\"ic\"><use href=\"#battery\"/></svg><span>受信時刻</span><strong id=\"age2\" style=\"margin-left:auto\">未受信</strong></div>\n"
  "  <div class=\"line req\"><span>充電判定</span><strong id=\"need2\">保留</strong></div>\n"
  "  <button id=\"end2\" class=\"endSummary\" disabled aria-label=\"TRAIN 2の充電終了を設定\"><span>充電終了</span><b>―</b></button>\n"
  " </div></div>\n"
  "  </section>\n"
  "  <section class=\"panel power\" aria-labelledby=\"trackControls\">\n"
  "   <div class=\"bar\"><h2 id=\"trackControls\"><svg class=\"ic\"><use href=\"#traffic\"/></svg>信号・充電制御</h2></div>\n"
  "   <div class=\"signalBlock\">\n"
  "    <div class=\"line\"><span>信号機</span><span class=\"small\" id=\"sensing\"></span></div>\n"
  "    <div class=\"seg\" id=\"signals\" role=\"group\" aria-label=\"信号機\">\n"
  "     <button disabled data-signal=\"green\"><i></i>進行</button>\n"
  "     <button disabled data-signal=\"yellow\"><i></i>注意</button>\n"
  "     <button disabled data-signal=\"red\"><i></i>停止</button>\n"
  "    </div>\n"
  "    <div class=\"camera\">\n"
  "    <div class=\"line\"><b>T2 カメラ・V13</b><strong id=\"cameraState\"></strong></div>\n"
  "    <p id=\"cameraNote\"></p>\n"
  "    </div>\n"
  "    <div class=\"line chargeTitle\"><span>無接点給電</span><span class=\"small\" id=\"powerStatus\"></span></div>\n"
  "    <div class=\"chargers\">\n"
  "     <button id=\"u1\" disabled data-pad=\"U1\"><svg class=\"ic\"><use href=\"#bolt\"/></svg><b>U1</b><span>21番</span><strong>―</strong></button>\n"
  "     <button id=\"u2\" disabled data-pad=\"U2\"><svg class=\"ic\"><use href=\"#bolt\"/></svg><b>U2</b><span>31番</span><strong>―</strong></button>\n"
  "    </div>\n"
  "    <div id=\"chargeReadings\"></div>\n"
  "    <p id=\"notice\" role=\"status\">基板の応答を待っています</p>\n"
  "    <p class=\"subtext\">給電を切ると車載電源が復旧し、列車が動く場合があります。</p>\n"
  "   </div>\n"
  "  </section>\n"
  " </aside>\n"
  " <section class=\"panel history\" aria-labelledby=\"history\">\n"
  "  <div class=\"bar\"><h2 id=\"history\"><svg class=\"ic\"><use href=\"#log\"/></svg>動作ログ</h2>\n"
  "   <span class=\"counter\" id=\"counter\"></span>\n"
  "   <button id=\"clear\"><svg class=\"ic\"><use href=\"#bin\"/></svg>クリア</button>\n"
  "  </div>\n"
  "  <ol id=\"entries\" aria-label=\"動作ログ、新しい順\"></ol>\n"
  " </section>\n"
  "</main>\n"
  "<dialog id=\"manual\" aria-labelledby=\"manualHeading\">\n"
  " <div class=\"bar\"><h2 id=\"manualHeading\"><svg class=\"ic\"><use href=\"#book\"/></svg>使い方・制御条件</h2><button id=\"dismiss\" aria-label=\"閉じる\"><svg class=\"ic\"><use href=\"#close\"/></svg></but"
  "ton></div>\n"
  " <div class=\"copy\">\n"
  "  <h3 class=\"confirmed\">実機用の充電操作</h3>\n"
  "  <p>U1は21・22番間、U2は31・32番間です。画面のU2は基板の第2出力U3です。列車の速度や信号は受信表示のみです。</p>\n"
  "  <h3>全列車が一旦停止</h3>\n"
  "  <p>給電は初期ONです。受電時に車載電源が切れる構造を使い、基板の電流が初期設定で400 mA以上になった時点を受電開始とみなします。初期設定では最低2秒待ちます。これは仮の待ち時間で、停止を検出するセンサーではありません。</p>\n"
  "  <p>21・31番の情報と給電前の最終受信電圧を照合します。設定値を超えていれば待機後に給電だけを解除します。設定値以下なら充電を続けます。初期設定では電流が150 mA以上200 mA未満で5秒続いたら給電を解除します。再発車はCASE4に任せます。</p>\n"
  "  <p>設定値は初期3.60 Vです。＋・−または直接入力で0.01 V刻みに変更できます。変更は基板に保存し、次の受電から使います。受電中の列車にはその時点の判定値を使い続けます。</p>\n"
  "  <h3>給電開始・終了の設定</h3>\n"
  "  <p>共通の開始電圧と最低停止時間は上段で、終了電流と継続時間はTRAIN 1とTRAIN 2の各欄で変更できます。U1は21番、U2は31番の位置情報を使います。どちらに止まっても列車番号で終了条件を選びます。電流が受電検知値に届かない場合は自動で解除しません。</p>\n"
  "  <h3>給電ボタン</h3>\n"
  "  <p>OFFで車載電源が復旧し、列車が動き出す場合があります。線路を確認してから操作してください。進入中と一旦停止中はOFFを受け付けません。解除後は同じ列車の22番・32番への到達を確認して次の給電に備えます。空き線を手動OFFにした場合は次の進入でONに戻ります。</p>\n"
  "  <p>電圧を最後に受信してから75秒を超えた、列車の特定ができない、受電が不安定などの場合は自動解除を保留します。列車と電流の実際の状態を確認してください。電圧表示は受電前の最終受信値です。基板側の電圧を列車の電圧としては使いません。</p>\n"
  "  <p class=\"note\">この画面と通信が切れても、充電基板の判定は継続します。画面を閉じても給電は停止しません。</p>\n"
  " </div>\n"
  "</dialog>\n"
  "<script>\n"
  "'use strict';\n"
  "const $=id=>document.getElementById(id);\n"
  "const lines={SUB:[21,'U1',22],MAIN:[31,'U2',32]};\n"
  "const signalText={green:'進行',yellow:'注意',red:'停止',none:'未検出'};\n"
  "const at=(s,p)=>s.cars.find(t=>t.pos===p),sensor=(s,p)=>at(s,p)||((p===21||p===31)?at(s,p===21?\"U1\":\"U2\"):undefined);\n"
  "const place=p=>p==='U1'?'21番（U1）':p==='U2'?'31番（U2）':p?p+'番':'不明',isArrival=p=>p===21||p===31;\n"
  "\n"
  "const svg=document.getElementById('track');\n"
  "const ns='http://www.w3.org/2000/svg';\n"
  "const accent='#b0f46a', blue='#55c6ff', orange='#ffae52';\n"
  "const active='#a5ec64', inactive='#738397', shared='#7e8d9c';\n"
  "const light={green:'#4be69a',yellow:'#ffd45e',red:'#ff6869'};\n"
  "let coords, links, small, raf;\n"
  "const label=(x,y,txt,color='#e3eaf2',size=18,weight=650,extra='')=>\n"
  "  '<text x=\"'+x+'\" y=\"'+y+'\" font-size=\"'+size+'\" font-weight=\"'+weight+'\" fill=\"'+color+'\" '+extra+'>'+txt+'</text>';\n"
  "const rect=(x,y,w,h,r,fill,extra='')=>'<rect x=\"'+x+'\" y=\"'+y+'\" width=\"'+w+'\" height=\"'+h+'\" rx=\"'+r+'\" fill=\"'+fill+'\" '+extra+'/>';\n"
  "const circle=(x,y,r,fill,extra='')=>'<circle cx=\"'+x+'\" cy=\"'+y+'\" r=\"'+r+'\" fill=\"'+fill+'\" '+extra+'/>';\n"
  "const arrow=(x,y,dir=0,c=active)=>'<path transform=\"translate('+x+' '+y+') rotate('+dir+')\" d=\"M-6 -7 5 0-6 7\" fill=\"none\" stroke=\"'+c+'\" stroke-width=\"3.5\" stroke-linecap=\"round\" "
  "stroke-linejoin=\"round\"/>';\n"
  "function rails(d,col,on){\n"
  " const tie=small?20:24,w=small?9:12;\n"
  " return '<g fill=\"none\" stroke-linejoin=\"round\">'+\n"
  "    (on?'<path d=\"'+d+'\" stroke=\"'+col+'\" stroke-width=\"21\" opacity=\".09\" filter=\"url(#blur)\"/>':'')+\n"
  "    '<path d=\"'+d+'\" stroke=\"#0c1117\" stroke-width=\"'+tie+'\"/>'+\n"
  "    '<path d=\"'+d+'\" stroke=\"'+col+'\" opacity=\"'+(on?.55:.47)+'\" stroke-width=\"'+tie+'\" stroke-dasharray=\"'+(small?'2.5 6':'3.5 7.5')+'\"/>'+\n"
  "    '<path d=\"'+d+'\" stroke=\"'+col+'\" stroke-width=\"'+w+'\"/>'+\n"
  "    '<path d=\"'+d+'\" stroke=\"#141c24\" stroke-width=\"'+(w-(small?3.4:4.6))+'\"/></g>';\n"
  "}\n"
  "function train(id,x,y,back,external=false) {\n"
  " const c=id==='T1'?blue:orange, k=external?(small?.52:.80):(small?1.02:1.21);\n"
  " // Locomotive side profile, with a cab, body and two bogies.\n"
  " return '<g id=\"car-'+id+'\" transform=\"translate('+x+' '+y+')\"><g transform=\"scale('+k+') translate(0 -3)\"><g class=\"shell\" transform=\"scale('+(back?-1:1)+' 1)\">'+\n"
  "   rect(-48,-17,96,36,10,c,'opacity=\".27\" filter=\"url(#blur)\"')+\n"
  "   rect(-43,7,86,10,4,'#0e141b')+\n"
  "   [-32,-23,21,30].map(px=>circle(px,15,4.5,'#10171e','stroke=\"#10171e\" stroke-width=\"2\"')+circle(px,15,2.6,'#a6b4c4')).join('')+\n"
  "   rect(-31,-22,21,6,2,'#718594')+rect(-7,-22,18,6,2,'#718594')+\n"
  "   '<path d=\"M-45 10V-12Q-45-19-38-19H27Q32-19 36-14L45 0V9Q45 13 41 13H-41Q-45 13-45 10Z\" fill=\"'+c+'\" stroke=\"#0c141a\" stroke-width=\"2\"/>'+\n"
  "   '<path d=\"M-40-15H27Q31-15 33-12\" stroke=\"white\" opacity=\".5\" fill=\"none\" stroke-width=\"2\"/>'+\n"
  "   rect(-39,-10,8,13,1.8,'#152634')+rect(-28,-10,8,13,1.8,'#152634')+\n"
  "   '<path d=\"M19-10H32L40 2H19Z\" fill=\"#152634\"/><path d=\"M23-9h6L21 1h-1v-5Z\" fill=\"#516474\"/>'+\n"
  "   rect(37,5,6,3,1.5,'#fff8d8')+rect(-43,5,4,3,1.5,'#ffc7ac')+\n"
  "   '</g>'+label(0,-2,id,'#0e161f',25,900)+' </g></g>';\n"
  "}\n"
  "function marker(x,y,num,c,car) {\n"
  " const ly=y-(small?48:55);\n"
  " let ret=label(x,ly,num,'#f3f7fd',small?31:30,800);\n"
  " if(isArrival(num)){\n"
  "   const tint=car?(car.id==='T1'?blue:orange):'#94a8b9';\n"
  "   ret+='<g transform=\"translate('+(x+(small?-36:41))+' '+ly+')\" stroke=\"'+tint+'\" stroke-width=\"2.4\" stroke-linecap=\"round\" fill=\"none\">'+\n"
  "    '<path d=\"M-6-6Q-12 0-6 6M-10-10Q-20 0-10 10M6-6Q12 0 6 6M10-10Q20 0 10 10\"/>'+circle(0,0,2.2,tint)+'</g>';\n"
  "   ret+=rect(x-19,y+24,38,4,2,tint);\n"
  " }\n"
  " if(!car) ret+=circle(x,y,small?9:11,'#10161e','stroke=\"'+c+'\" stroke-width=\"3\"')+circle(x,y,3.5,c);\n"
  " return ret;\n"
  "}\n"
  "function chargingPoint(x,y,name,on,car){\n"
  " const ly=y-(small?48:55),color=on?'#ffdb6b':'#d3deeb';\n"
  " let out=label(x,ly,name,color,small?25:26,800);\n"
  " out+='<path transform=\"translate('+(x-31)+' '+ly+')\" d=\"M3 -11 -6 1H0L-2 11 7 -2H1Z\" fill=\"'+color+'\"/>';\n"
  " out+=rect(x-32,y+23,64,5,2.5,on?'#ffdb6b':'#8192a1');\n"
  " if(on) out+=rect(x-32,y+20,64,9,3,'#ffdb6b','filter=\"url(#blur)\" opacity=\".72\"');\n"
  " if(!car){\n"
  "   out+=rect(x-19,y-15,38,30,8,on?'#47391a':'#202936','stroke=\"'+color+'\" stroke-width=\"2\"');\n"
  "   for(let i=-1;i<=1;i++) out+='<path d=\"M'+(x-11+i*6)+' '+y+'q5 -13 10 0t10 0\" fill=\"none\" stroke=\"'+color+'\" stroke-width=\"1.8\"/>';\n"
  " }\n"
  " return out;\n"
  "}\n"
  "function head(s,x,y){\n"
  " const v=s.signal,c=light[v]||'#ced8e2';\n"
  " const lamps=['green','yellow','red'].map((name,i)=>{\n"
  "   const px=i*20-20;\n"
  "   return (v===name?circle(px,0,10,c,'filter=\"url(#blur)\" opacity=\".7\"'):'')+\n"
  "    circle(px,0,6.6,v===name?c:'#354150');\n"
  " }).join('');\n"
  " return '<g transform=\"translate('+x+' '+y+')\">'+rect(-38,-15,76,30,15,'#090e14','stroke=\"#475461\" stroke-width=\"1.6\"')+lamps+\n"
  "    label(small?0:-89,small?32:1,small?signalText[v]:'信号機',small?c:'#dae3ec',20,650)+\n"
  "    (small?'':label(84,1,signalText[v],c,21,700))+'</g>';\n"
  "}\n"
  "function diagram(s) {\n"
  " const line=s.route;\n"
  " const det=sensor(s,10);\n"
  " const w=small?440:840,h=small?414:404;\n"
  " const cx=w/2, top=small?87:87, sub=small?215:217,main=small?346:343;\n"
  " const mid=(sub+main)/2;\n"
  " const left=small?36:60,right=w-left;\n"
  " // Station traffic goes from right to left. The upper single track returns left to right.\n"
  " const west=small?62:159,east=w-west;\n"
  " const bend=small?44:86;\n"
  " const westEnd=west+bend,eastEnd=east-bend;\n"
  " const arrivalX=small?322:556, departX=w-arrivalX, coilX=(arrivalX+departX)/2;\n"
  " const outboundX=small?55:146,returnX=w-outboundX;\n"
  " const half=(top+mid)/2;\n"
  " const exit=`M${outboundX} ${mid} Q${left} ${mid} ${left} ${half} T${outboundX} ${top}`;\n"
  " const center=`M${outboundX} ${top} H${cx}`;\n"
  " const entry=`M${cx} ${top} H${returnX} Q${right} ${top} ${right} ${half} T${returnX} ${mid}`;\n"
  " const dep=y=>`M${departX} ${y} H${westEnd} C${westEnd-bend*.44} ${y} ${west+bend*.44} ${mid} ${west} ${mid} H${outboundX}`;\n"
  " const arr=y=>`M${returnX} ${mid} H${east} C${east-bend*.44} ${mid} ${eastEnd+bend*.44} ${y} ${eastEnd} ${y} H${arrivalX}`;\n"
  " const straight=(y,from=arrivalX,to=departX)=>`M${from} ${y} H${to}`;\n"
  " const paths=y=>arr(y)+' '+straight(y)+' '+dep(y);\n"
  " const c=(line||s.cars.some(t=>t.pos>=3&&t.pos<=13))?active:shared;\n"
  " const ten=small?295:528;\n"
  " coords={U1:[coilX,sub],U2:[coilX,main],21:[arrivalX,sub],22:[departX,sub],31:[arrivalX,main],32:[departX,main],\n"
  "  3:[outboundX,mid],4:[left,half],5:[outboundX,top],10:[ten,top],11:[returnX,top],12:[right,half],13:[returnX,mid]};\n"
  " for(let n=6;n<=9;n++)coords[n]=[outboundX+(ten-outboundX)*(n-5)/5,top];\n"
  " links={'21-U1':straight(sub,arrivalX,coilX),'U1-22':straight(sub,coilX,departX),\n"
  "        '31-U2':straight(main,arrivalX,coilX),'U2-32':straight(main,coilX,departX),\n"
  "        '22-3':dep(sub),'32-3':dep(main),'13-21':arr(sub),'13-31':arr(main)};\n"
  " for(let n=3;n<=12;n++){\n"
  "   const corner=({3:[left,mid],4:[left,top],11:[right,top],12:[right,mid]})[n];\n"
  "   links[n+'-'+(n+1)]='M'+coords[n].join(' ')+(corner?' Q'+corner.join(' ')+' ':' L')+coords[n+1].join(' ');\n"
  " }\n"
  " let body='<defs><filter id=\"blur\" x=\"-60%\" y=\"-60%\" width=\"220%\" height=\"220%\"><feGaussianBlur stdDeviation=\"5\"/></filter></defs>';\n"
  " body+=rails(exit+' '+center+' '+entry,c,!!line);\n"
  " for(const which of ['SUB','MAIN'].sort((u,v)=>Number(u===line)-Number(v===line))){\n"
  "   const on=which===line, col=on?active:inactive;\n"
  "   const y=which==='MAIN'?main:sub;\n"
  "   body+=rails(paths(y),col,on);\n"
  "   const lx=small?cx:145, ly=small?y+52:y;\n"
  "   body+=rect(lx-(small?40:45),ly-17,small?80:90,34,6,on?'#253822':'#202a35','stroke=\"'+(on?'#527838':'#3f4c59')+'\"');\n"
  "   body+=label(lx,ly+1,which,on?accent:'#cbd6e3',21,800,'letter-spacing=\".7\"');\n"
  "   const [a,coil,b]=lines[which];\n"
  "   body+=arrow((arrivalX+coilX)/2,y,180,col)+arrow((coilX+departX)/2,y,180,col);\n"
  "   body+=marker(arrivalX,y,a,col,sensor(s,a))+marker(departX,y,b,col,at(s,b));\n"
  "   body+=chargingPoint(coilX,y,coil,!!at(s,coil),at(s,coil));\n"
  " }\n"
  " for(const x of [west,east]) body+=circle(x,mid,6.5,'#131920','stroke=\"'+c+'\" stroke-width=\"3\"');\n"
  " body+=arrow((coords[7][0]+coords[8][0])/2,top,0,c)+arrow((coords[10][0]+coords[11][0])/2,top,0,c);\n"
  " for(let n=3;n<=13;n++){\n"
  "   const [x,y]=coords[n];\n"
  "   const car=at(s,n),tint=car?(car.id==='T1'?blue:orange):'#b6c5d4';\n"
  "   if(n===10){\n"
  "     const stroke=det?'#ffce65':'#8ed8ed';\n"
  "     body+=rect(x-13,top-17,26,34,5,stroke,'opacity=\".18\"')+\n"
  "     '<path d=\"M'+(x-12)+' '+(top-16)+'h24m-24 32h24\" stroke=\"'+stroke+'\" stroke-width=\"4\" stroke-linecap=\"round\"/>'+\n"
  "     rect(x-2,top-13,4,26,2,stroke);\n"
  "   }else if(!car)body+=circle(x,y,small?4:5,'#10161e','stroke=\"'+c+'\" stroke-width=\"2\"');\n"
  "   let tx=x,ty=y+(small?31:32);\n"
  "   if(n===3||n===13){tx=x+(n===3?1:-1)*(small?43:64);ty=y-(small?8:0)}\n"
  "   if(n===4||n===12){tx=x+(n===4?1:-1)*(small?46:62);ty=y-(small?26:31)}\n"
  "   body+=label(tx,ty,n,n===10&&!det?'#8ed8ed':tint,small?18:19,700);\n"
  " }\n"
  " body+=head(s,small?380:697,small?20:35);\n"
  " body+=label(small?65:148,small?34:37,small?'単線':'外周（単線）','#cad4e0',20,600);\n"
  " const tint=det?'#ffce65':'#8ed8ed';\n"
  " body+='<g transform=\"translate('+(small?219:420)+' '+(small?35:37)+')\">'+\n"
  "  '<g transform=\"translate(-77 0)\" stroke=\"'+tint+'\" stroke-width=\"2\" stroke-linecap=\"round\" fill=\"none\"><path d=\"M-5-5Q-10 0-5 5M-8-8Q-16 0-8 8M5-5Q10 0 5 5M8-8Q16 0 8 8\"/>'+circl"
  "e(0,0,2,tint)+'</g>'+\n"
  "  label(11,1,det?det.id+' 10番検知':'10番センサー',tint,21,750)+'</g>';\n"
  " for(const t of s.cars)if(coords[t.pos])body+=train(t.id,...coords[t.pos],!(t.pos>=4&&t.pos<=11),t.pos<=13);\n"
  " return '<svg viewBox=\"0 0 '+w+' '+h+'\" xmlns=\"'+ns+'\" role=\"img\" aria-label=\"'+s.cars.map(t=>t.id+' は'+place(t.pos)).join('、')+'。信号は'+signalText[s.signal]+'。'+(line||'周回なし')+'。U1は"
  "22番と21番の中間、U2は32番と31番の中間です。\">'+body+'</svg>';\n"
  "}\n"
  "function renderMap(s,p,duration=0){\n"
  " cancelAnimationFrame(raf);\n"
  " small=svg.clientWidth<645;\n"
  " svg.innerHTML=diagram(s);\n"
  "}\n"
  "\n"
  "let state=null,lastGood=0,busy=false,polling=false,entries=0,previous='',sketch={cars:[],route:null,signal:'none'};\n"
  "const fmt=v=>(v/100).toFixed(2);\n"
  "const route=p=>p===1?'SUB':p===2?'MAIN':null;\n"
  "const named=p=>typeof p==='string'?place(p):[21,22].includes(p)?'SUB '+place(p):[31,32].includes(p)?'MAIN '+place(p):p>=3&&p<=13?'外周 '+place(p):'未受信';\n"
  "const ageText=ms=>ms===null?'未受信':ms<1000?'1秒未満':Math.floor(ms/1000)+'秒前';\n"
  "function log(text){\n"
  " const li=document.createElement('li'),tm=document.createElement('time'),desc=document.createElement('span');\n"
  " desc.textContent=text;tm.textContent=new Date().toLocaleTimeString('ja-JP',{hour12:false});li.append(tm,desc);\n"
  " const list=$('entries');list.prepend(li);if(list.children.length>60)list.lastChild.remove();\n"
  " $('counter').textContent=++entries+' 件';\n"
  "}\n"
  "const fresh=()=>state&&Date.now()-lastGood<4000;\n"
  "function lock(){\n"
  " const off=busy||!fresh();\n"
  " for(const id of ['limit','u1','u2','plus','minus'])$(id).disabled=off;\n"
  " for(const id of ['openRules','end1','end2','limit','plus','minus'])$(id).disabled=off||!state.writable;\n"
  " if(!off&&state.writable){$('minus').disabled=state.limit<=300;$('plus').disabled=state.limit>=419}\n"
  "}\n"
  "function clearLink(){\n"
  " state=null;lastGood=0;lock();\n"
  " $('linked').textContent='通信待ち';$('mode').textContent='未接続';$('mode').className='mode';\n"
  " $('what').textContent='未接続';$('next').textContent='充電基板からの応答を確認できません。';\n"
  " $('notice').textContent='通信が戻るまで変更できません。自動で再接続します。';\n"
  " $('chargeReadings').replaceChildren();$('padStatus').hidden=true;\n"
  " for(const i of [1,2]){\n"
  "  $('u'+i).querySelector('strong').textContent='不明';$('u'+i).setAttribute('aria-pressed','false');\n"
  "  $('age'+i).textContent='未受信';$('volt'+i).value='―';$('need'+i).textContent='保留';\n"
  "  $('loc'+i).textContent='未受信';$('state'+i).textContent='不明';$('motion'+(i-1)).textContent='T'+i+'　未受信';\n"
  " }\n"
  " for(const id of ['sensor21','sensor31','cameraState','sensing','inRoute','outRoute','elapsed'])$(id).textContent='―';\n"
  " for(const b of document.querySelectorAll('[data-signal]'))b.setAttribute('aria-pressed','false');\n"
  " $('compactSignal').textContent='信号不明';$('cameraNote').textContent='';$('operation').textContent='自動走行';\n"
  " sketch={cars:[],route:null,signal:'none'};renderMap(sketch);\n"
  "}\n"
  "function paint(d){\n"
  " if(!d||d.app!=='ChargePanel_360'||!Array.isArray(d.trains)||d.trains.length!==2||!Array.isArray(d.pads)||d.pads.length!==2||!Number.isInteger(d.limit)||!Number.isInteger(d.rev)||t"
  "ypeof d.key!=='string')throw Error('基板を識別できません');\n"
  " const linked=!state;state=d;lastGood=Date.now();\n"
  " $('linked').textContent='充電基板・接続中';$('mode').textContent=d.station?'運行受信中':'駅の受信待ち';\n"
  " $('mode').className='mode'+(d.station?' running':'');\n"
  " $('operation').textContent='CASE4 自動走行';\n"
  " $('elapsed').textContent=new Date().toLocaleTimeString('ja-JP',{hour12:false});\n"
  " $('inRoute').textContent=route(d.sin)||'―';$('outRoute').textContent=route(d.sout)||'―';\n"
  " if(document.activeElement!==$('limit'))$('limit').value=fmt(d.limit);\n"
  " const signal=['none','red','yellow','green'][d.sig]||'none';\n"
  " const cars=d.trains.map((t,i)=>({id:'T'+(i+1),pos:d.station?t.pos:null}));\n"
  " if(d.station)for(const [i,p] of d.pads.entries()){\n"
  "  const t=cars[p.car-1];\n"
  "  if(t&&t.pos===(i?31:21))t.pos=i?'U2':'U1';\n"
  " }\n"
  " sketch={cars,signal,route:route(d.sout)||route(d.sin)};\n"
  " const key=JSON.stringify(sketch);\n"
  " if(key!==previous||linked){renderMap(sketch);previous=key}\n"
  " for(const p of [21,31]){\n"
  "  const t=sensor(sketch,p),el=$('sensor'+p);el.className=t?t.id:'';\n"
  "  el.textContent=!d.station?'不明':t?t.id+' 検知':'未検知';\n"
  " }\n"
  " $('compactSignal').textContent='信号・'+signalText[signal];\n"
  " const at10=at(sketch,10);\n"
  " $('sensing').textContent='10番センサー　'+(!d.station?'不明':at10?at10.id+' 検知中':'未検知');\n"
  " $('cameraState').textContent=signalText[signal];$('cameraNote').textContent='T2の受信情報を表示。カメラの設定は変更しません。';\n"
  " for(const b of document.querySelectorAll('[data-signal]'))b.setAttribute('aria-pressed',b.dataset.signal===signal);\n"
  " for(let i=0;i<2;i++){\n"
  "  const t=d.trains[i],n=i+1;\n"
  "  $('state'+n).textContent=!d.station?'未受信':t.speed?'速度指令あり':'速度指令 0';\n"
  "  $('loc'+n).textContent=named(cars[i].pos);\n"
  "  $('end'+n).querySelector('b').textContent=d['endMA'+n]+' mA未満・'+d['endSec'+n]+'秒';\n"
  "  $('motion'+i).textContent='T'+n+'　'+named(cars[i].pos)+(d.station?'　速度指令 '+t.speed:'');\n"
  "  $('volt'+n).value=t.mv?(t.mv/1000).toFixed(3):'―';\n"
  "  $('age'+n).textContent=ageText(t.age);\n"
  "  $('need'+n).textContent=['判定保留', '充電必要','充電不要'][t.need]||'不明';\n"
  "  $('need'+n).style.color=t.need===1?'#ffdb78':t.need===2?'#b0f46a':'#bccadc';\n"
  "  const p=d.pads[i],b=$('u'+n);\n"
  "  b.setAttribute('aria-pressed',String(p.on));b.querySelector('strong').textContent=p.on?'ON':'OFF';\n"
  "  b.setAttribute('aria-label','U'+n+' 給電 '+(p.on?'ON':'OFF'));\n"
  " }\n"
  " $('chargeReadings').replaceChildren();\n"
  " for(const [i,p] of d.pads.entries()){\n"
  "  const row=document.createElement('div'),name=document.createElement('b'),phase=document.createElement('span'),amp=document.createElement('strong'),info=document.createElement('sm"
  "all');\n"
  "  name.textContent='U'+(i+1);\n"
  "  phase.textContent=!p.on?'給電OFF':!p.ok?'計測待ち':p.st===2?'充電完了':p.st===1?'充電中':'待機中';\n"
  "  amp.textContent=p.ok?p.ma+' mA':'―';\n"
  "  info.textContent=p.note||'';\n"
  "  row.append(name,phase,amp);if(p.note)row.append(info);$('chargeReadings').append(row);\n"
  " }\n"
  " $('powerStatus').textContent='U2 は基板の U3';\n"
  " $('what').textContent='充電判定';\n"
  " $('next').textContent='設定 '+fmt(d.limit)+' V 以下　'+d.trains.map((t,i)=>'T'+(i+1)+' '+$('need'+(i+1)).textContent).join(' ／ ');\n"
  " if(linked){log('充電基板に接続。設定 '+fmt(d.limit)+' V');$('notice').textContent='給電のON・OFFと開始・終了の条件を変更できます。'}\n"
  " lock();\n"
  "}\n"
  "async function request(url,options={}){\n"
  " const ctrl=new AbortController(),timer=setTimeout(()=>ctrl.abort(),3000);\n"
  " try{\n"
  "  const response=await fetch(url,{...options,cache:'no-store',mode:'same-origin',signal:ctrl.signal});\n"
  "  if(!response.ok)throw Object.assign(Error('HTTP '+response.status),{status:response.status});\n"
  "  return await response.json();\n"
  " }finally{clearTimeout(timer)}\n"
  "}\n"
  "let cycle=0;\n"
  "async function poll(){\n"
  " if(polling||busy||document.hidden)return;\n"
  " const id=cycle;polling=true;\n"
  " try{const d=await request('/charge/state');if(!busy&&id===cycle)paint(d)}\n"
  " catch{if(!busy&&id===cycle)clearLink()}\n"
  " finally{polling=false}\n"
  "}\n"
  "async function apply(name,value){\n"
  " if(!fresh()||busy)return;\n"
  " const d=state,threshold=name==='threshold',idx=name==='U1'?0:1;\n"
  " if(threshold&&(!Number.isInteger(value)||value<300||value>419)){\n"
  "  $('notice').textContent='3.00〜4.19 Vの範囲で指定してください。';$('limit').value=fmt(d.limit);return;\n"
  " }\n"
  " if(threshold&&value===d.limit)return;\n"
  " if(!threshold&&!confirm(name+' の給電を'+(value?'ONにします。受電した列車の電源が切れます。':'OFFにします。車載電源が復旧し、列車が動く場合があります。')+'\\n線路と列車の状態を確認しましたか？'))return;\n"
  " if(busy||!state||d.rev!==state.rev){$('notice').textContent='状態を更新してから、もう一度操作してください。';poll();return}\n"
  " busy=true;cycle++;lock();\n"
  " const msg=threshold?'充電開始電圧 '+fmt(value)+' V':name+' 給電'+(value?'ON':'OFF');\n"
  " try{\n"
  "  const reply=await request('/charge/set',{method:'POST',headers:{'X-Charge-Key':d.key},body:new URLSearchParams({field:name,value:String(value),rev:String(d.rev)})});\n"
  "  if(reply.key!==d.key||(threshold?reply.limit!==value:Number(reply.pads[idx].on)!==value))throw Error('未確認');\n"
  "  paint(reply);$('notice').textContent=msg+' を確認しました。';log(msg);\n"
  " }catch(e){\n"
  "  if(e.status){\n"
  "   const text=e.status===423?'進入中または一旦停止中です。OFFは受け付けていません。':e.status===409?'状態が変わりました。最新の表示を確認してください。':e.status===503?'基板に設定を保存できませんでした。':'操作が拒否されました。基板の状態を確認してください。';\n"
  "   $('notice').textContent=text;log(text);\n"
  "  }else{clearLink();log('変更結果が不明です。再受信後に状態を確認してください。')}\n"
  " }finally{busy=false;lock();if(!state)poll()}\n"
  "}\n"
  "for(const i of [1,2])$('u'+i).onclick=()=>{if(state)apply('U'+i,state.pads[i-1].on?0:1)};\n"
  "$('plus').onclick=()=>{if(state)apply('threshold',state.limit+1)};\n"
  "$('minus').onclick=()=>{if(state)apply('threshold',state.limit-1)};\n"
  "$('limit').onchange=()=>{\n"
  " const el=$('limit'),n=el.valueAsNumber;\n"
  " if(!state)return;\n"
  " el.value=fmt(state.limit);\n"
  " if(!Number.isFinite(n)||Math.abs(n*100-Math.round(n*100))>1e-6){$('notice').textContent='電圧は0.01 V刻みです。';return}\n"
  " apply('threshold',Math.round(n*100));\n"
  "};\n"
  "$('limit').onkeydown=e=>{if(e.key==='Enter')e.target.blur()};\n"
  "$('clear').onclick=()=>{$('entries').replaceChildren();$('counter').textContent='0 件';entries=0};\n"
  "$('help').onclick=()=>$('manual').showModal();$('dismiss').onclick=()=>$('manual').close();\n"
  "$('enlarge').onclick=()=>{\n"
  " const on=document.documentElement.classList.toggle('extra');\n"
  " $('enlarge').setAttribute('aria-pressed',on);$('enlarge').querySelector('b').textContent=on?'元の大きさ':'特大表示';\n"
  " $('enlarge').querySelector('span').textContent=on?'A−':'A＋';renderMap(sketch);\n"
  "};\n"
  "new ResizeObserver(()=>renderMap(sketch)).observe($('track'));\n"
  "document.addEventListener('visibilitychange',()=>{if(document.hidden){cycle++;clearLink()}else poll()});\n"
  "clearLink();poll();setInterval(poll,1000);\n"
  "\n"
  ";(()=>{\n"
  "const defaults=Object.freeze({limit:360,startMA:400,stopSec:2,endMA1:200,endSec1:5,endMA2:200,endSec2:5});\n"
  "const fields=Object.keys(defaults);\n"
  "const specs={\n"
  " limit:['充電開始電圧','V',300,419,1,'以下で充電'],\n"
  " startMA:['受電検知電流','mA',200,1000,10,'以上で検知'],\n"
  " stopSec:['最低停止時間','秒',1,30,1,'全列車共通'],\n"
  " endMA1:['終了電流','mA',151,500,5,'未満'],\n"
  " endSec1:['継続時間','秒',1,60,1,'連続で判定']\n"
  "};\n"
  "specs.endMA2=specs.endMA1;specs.endSec2=specs.endSec1;\n"
  "function problem(v){\n"
  " for(const k of fields){\n"
  "  const [title,unit,min,max]=specs[k];\n"
  "  if(!Number.isInteger(v[k])||v[k]<min||v[k]>max)\n"
  "   return [k,(k.startsWith('end')?'TRAIN '+k.slice(-1)+'　':'')+title+'は'+fmt(k,min)+'〜'+fmt(k,max)+' '+unit+'で指定してください。'];\n"
  "  if(k.startsWith('endMA')&&v[k]>=v.startMA)return [k,'TRAIN '+k.slice(-1)+' の終了電流は受電検知電流より低くしてください。'];\n"
  " }\n"
  " return null;\n"
  "}\n"
  "const fmt=(k,v)=>k==='limit'?(v/100).toFixed(2):String(v);\n"
  "const id=k=>'set_'+k, get=k=>document.getElementById(id(k));\n"
  "const ico=(name)=>'<svg class=\"ic\" aria-hidden=\"true\"><use href=\"#'+name+'\"/></svg>';\n"
  "function row(k){\n"
  " const [title,unit,min,max,step,tail]=specs[k];\n"
  " const name=(k.startsWith('end')?'TRAIN '+k.slice(-1)+'の':'')+title;\n"
  " return '<div class=\"setting-row\"><label for=\"'+id(k)+'\">'+title+'<small>'+tail+'</small></label><div class=\"setting-controls\">'+\n"
  " '<button type=\"button\" aria-label=\"'+name+'を下げる\" data-adjust=\"-'+step+'\" data-key=\"'+k+'\">−</button>'+\n"
  " '<div><input id=\"'+id(k)+'\" type=\"number\" aria-label=\"'+name+'\" min=\"'+fmt(k,min)+'\" max=\"'+fmt(k,max)+'\" step=\"'+fmt(k,1)+'\" inputmode=\"'+(k==='limit'?'decimal':'numeric')+'\"><sp"
  "an>'+unit+'</span></div>'+\n"
  " '<button type=\"button\" aria-label=\"'+name+'を上げる\" data-adjust=\"'+step+'\" data-key=\"'+k+'\">＋</button></div></div>';\n"
  "}\n"
  "function card(n){\n"
  " return '<section id=\"endCard'+n+'\" class=\"endCard T'+n+'\"><h3>'+ico('train')+'TRAIN '+n+'<span>充電終了</span></h3>'+\n"
  " row('endMA'+n)+row('endSec'+n)+'<p class=\"example\" id=\"example'+n+'\"></p></section>';\n"
  "}\n"
  "function rulesView({read,save,hardware=false,exit}){\n"
  " const dialog=document.createElement('dialog');\n"
  " dialog.id='chargeRules';dialog.setAttribute('aria-labelledby','rulesTitle');\n"
  " dialog.innerHTML='<div class=\"rulesHead\"><h2 id=\"rulesTitle\">'+ico('controls')+'給電開始・終了の設定</h2><button type=\"button\" id=\"closeRules\" aria-label=\"設定を閉じる\">閉じる</button></div>'+\n"
  " '<div class=\"ruleBody\"><section class=\"startCard\"><h3>'+ico('bolt')+'充電開始<span>TRAIN 1・2 共通</span></h3>'+\n"
  " '<div class=\"startGrid\">'+row('limit')+row('stopSec')+'</div>'+\n"
  " '<p id=\"decisionLine\"></p><details id=\"detection\"><summary>受電検知の設定</summary>'+row('startMA')+\n"
  " '<p>U1・U2は給電ONで待機します。受電検知電流は、列車が給電を受け始めたとみなす電流です。初期値は400 mAです。</p></details></section>'+\n"
  " '<div class=\"finishGrid\">'+card(1)+card(2)+'</div>'+\n"
  " '<p class=\"ruleWhy\">給電中は車載電源が切れるため、基板の電流で終了を判定します。150 mA未満は離脱扱いです。</p></div>'+\n"
  " '<div class=\"ruleFoot\"><p id=\"rulesMsg\" role=\"status\"></p><div><button id=\"defaults\" type=\"button\">初期値に戻す</button><button id=\"saveRules\" type=\"button\">設定を保存</button></div></div>';"
  "\n"
  " document.body.append(dialog);\n"
  " const el=k=>document.getElementById(k),msg=el('rulesMsg');\n"
  " const buttons=Array.from(dialog.querySelectorAll('[data-adjust]'));\n"
  " let busy=false,stored=null;\n"
  " const instructions=hardware?'充電基板に保存し、次の受電から使います。':'模擬設定をこのブラウザーに保存します。実機未接続';\n"
  " function status(t,err=false){msg.textContent=t;msg.classList.toggle('bad',err)}\n"
  " function readField(k){\n"
  "  const value=get(k).valueAsNumber*(k==='limit'?100:1);\n"
  "  return Math.abs(value-Math.round(value))<1e-6?Math.round(value):NaN;\n"
  " }\n"
  " function values(){return Object.fromEntries(fields.map(k=>[k,readField(k)]))}\n"
  " function refresh(){\n"
  "  const v=values(),bad=problem(v);\n"
  "  for(const k of fields)get(k).setAttribute('aria-invalid',String(k===bad?.[0]));\n"
  "  for(const b of buttons){\n"
  "   const k=b.dataset.key,step=Number(b.dataset.adjust);\n"
  "   b.disabled=busy||!stored||(step<0?v[k]<=specs[k][2]:v[k]>=specs[k][3]);\n"
  "  }\n"
  "  el('decisionLine').textContent=bad&&['limit','stopSec'].includes(bad[0])?'全列車がU1・U2で一旦停止します。':\n"
  "   'U1（21番）・U2（31番）で全列車が一旦停止。'+fmt('limit',v.limit)+' Vを超えたら、'+v.stopSec+'秒後に給電だけを解除します。';\n"
  "  for(const n of [1,2])el('example'+n).textContent=bad?.[0].endsWith(String(n))?'設定を確認してください':\n"
  "   '150 mA以上 '+v['endMA'+n]+' mA未満で'+v['endSec'+n]+'秒後に解除';\n"
  "  if(bad)status(bad[1],true);\n"
  "  else status(instructions);\n"
  " }\n"
  " function lock(on){\n"
  "  busy=on;for(const e of dialog.querySelectorAll('input,button'))e.disabled=on;\n"
  "  el('closeRules').disabled=on&&!!stored;\n"
  " }\n"
  " function fill(v){for(const k of fields)get(k).value=fmt(k,v[k]);refresh()}\n"
  " function close(){dialog.close();exit?.()}\n"
  " dialog.oncancel=e=>{e.preventDefault();if(!busy||!stored)close()};\n"
  " el('closeRules').onclick=close;\n"
  " el('defaults').onclick=()=>{fill(defaults);status('初期値を表示中です。「設定を保存」で確定します。')};\n"
  " for(const k of fields)get(k).oninput=refresh;\n"
  " for(const b of buttons)b.onclick=()=>{\n"
  "  const k=b.dataset.key,[,,min,max]=specs[k],n=readField(k);\n"
  "  get(k).value=fmt(k,Math.max(min,Math.min(max,(Number.isFinite(n)?n:stored[k])+Number(b.dataset.adjust))));\n"
  "  refresh();\n"
  " };\n"
  " async function commit(){\n"
  "  if(busy||!stored)return;\n"
  "  const v=values(),bad=problem(v);\n"
  "  if(bad){\n"
  "   if(bad[0]==='startMA')el('detection').open=true;\n"
  "   get(bad[0]).focus();status(bad[1],true);return;\n"
  "  }\n"
  "  if(hardware&&!confirm('充電基板に設定を保存します。次の受電から使います。よろしいですか？'))return;\n"
  "  lock(true);status('保存中…');\n"
  "  try{\n"
  "   await save(v);stored=v;lock(false);fill(v);\n"
  "   status(hardware?'充電基板に保存しました。次の受電から有効です。':'保存しました。シミュレーターに反映しました。');\n"
  "   el('closeRules').textContent='閉じる';\n"
  "  }catch(e){lock(false);refresh();status(e.message||'保存できませんでした。',true)}\n"
  " }\n"
  " el('saveRules').onclick=commit;\n"
  " return async function open(n){\n"
  "  stored=null;lock(true);el('detection').open=false;status('設定を読み込んでいます…');\n"
  "  dialog.showModal();dialog.scrollTop=0;\n"
  "  try{\n"
  "   const v=await read();\n"
  "   if(problem(v))throw Error('設定値を確認できません。');\n"
  "   stored=v;lock(false);fill(v);\n"
  "   if(n===1||n===2)el('endCard'+n).scrollIntoView({block:'center'});\n"
  "  }catch(e){status(e.message||'設定を読み込めませんでした。',true)}\n"
  " };\n"
  "}\n"
  "\n"
  "let original=null;\n"
  "const fetchConfig=async()=>{\n"
  " const d=await request('/charge/state');\n"
  " if(d.app!=='ChargePanel_360'||!d.writable||problem(d))throw Error('基板の保存領域と受信状態を確認してください。');\n"
  " return d;\n"
  "};\n"
  "const showRules=rulesView({\n"
  " hardware:true,\n"
  " read:async()=>{\n"
  "  try{original=await fetchConfig();return original}\n"
  "  catch{throw Error('設定を受信できません。充電基板のAPと保存領域を確認してください。')}\n"
  " },\n"
  " save:async v=>{\n"
  "  if(busy||!original)throw Error('設定をもう一度開いてください。');\n"
  "  busy=true;cycle++;lock();\n"
  "  try{\n"
  "   const d=await fetchConfig();\n"
  "   if(d.key!==original.key||fields.some(k=>original[k]!==d[k]))throw Error('他の操作で設定が変わりました。一度閉じてから開き直してください。');\n"
  "   const result=await request('/charge/set',{method:'POST',headers:{'X-Charge-Key':d.key},\n"
  "      body:new URLSearchParams({field:'rules',rev:String(d.rev),...v})});\n"
  "   if(result.key!==d.key||fields.some(k=>result[k]!==v[k]))throw Error('保存結果が一致しません。設定を再確認してください。');\n"
  "   original=result;paint(result);log('給電開始・終了の設定を保存しました。');\n"
  "  }catch(e){\n"
  "   if(e.status===409)throw Error('基板の状態が変わりました。確認後に再度保存してください。');\n"
  "   if(e.status===503)throw Error('基板に保存できません。変更は無効です。');\n"
  "   if(e.status||e instanceof TypeError||e.name==='AbortError')throw Error('保存結果が不明です。設定を開き直して確認してください。');\n"
  "   throw e;\n"
  "  }finally{busy=false;lock()}\n"
  " },\n"
  " exit:()=>{if(location.pathname==='/charge/settings')history.replaceState(null,'','/charge')}\n"
  "});\n"
  "$('openRules').onclick=()=>showRules(0);\n"
  "for(let n=1;n<=2;n++)$('end'+n).onclick=()=>showRules(n);\n"
  "if(location.pathname==='/charge/settings')showRules(0);\n"
  "\n"
  "})();\n"
  "</script>\n"
  "</body></html>\n";

// 充電操作と電圧・電流情報の受け渡し
namespace panel {
using namespace chargepanel;
static Preferences prefs;
static bool writable=false;
static Settings settings;
static bool meterReady[2]={false,false};
static uint32_t lastReading[2]={0,0};
static uint32_t revision=0;
static String key;
static Trains last;
static Channel channels[2];
static bool meterOK[2]={false,false};
static float rawmA[2]={0,0};
static portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
static const char *keys[]={"X-Charge-Key","Origin"};

inline void received(const CombinedPayload& p);
inline void received(const CombinedPayload& p){
  const uint32_t now=millis();
  portENTER_CRITICAL(&mux);
  if(p.header==99 && p.data88==88){
    // A station relay is not a fresh battery sample.
    last.pos[0]=p.train1_poji;last.pos[1]=p.train2_poji;
    last.speed[0]=p.train1_speed;last.speed[1]=p.train2_speed;
    last.in=p.Data5_SIn;last.out=p.Data6_SOut;
    last.stamp=now;last.seen=true;
  }
  if((p.header==97||p.header==98)&&p.data88==88){
    last.volts[p.header==97?0:1].update(p.voltage,now);
  }
  if(p.header==98&&(p.data88==70||p.data88==88||p.data88==85)){
    last.signal=p.fb_light4;last.signalAt=now;
  }
  portEXIT_CRITICAL(&mux);
}
inline Trains copyTrains();
inline Trains copyTrains(){
  portENTER_CRITICAL(&mux);
  Trains data=last;
  portEXIT_CRITICAL(&mux);
  return data;
}
inline StationData& meter(int i);
inline StationData& meter(int i){return i?stData1:stData0;}
inline void output(int i);
inline void output(int i){
  const bool on=channels[i].enabled();
  if(i==0)chargeEnabled0=on;else chargeEnabled1=on;
  applyChargePinState(i);
  StationData& sd=meter(i);
  sd.state=STATE_IDLE;sd.completeTimer=0;
  sd.est_charge_phase=on?"給電待機":"給電OFF";
  ++revision;
}
inline const Settings& rule(int lane);
inline const Settings& rule(int lane){
  return channels[lane].phase==Phase::Contact ? channels[lane].active : settings;
}
inline void sample(int i,bool ok,float ma);
inline void sample(int i,bool ok,float ma) {
  const Trains data=copyTrains();
  rawmA[i]=ok?ma:0;meterOK[i]=ok;
  auto& c=channels[i];const Phase prev=c.phase;
  auto changed=c.tick(i,data,millis(),ok,ma,meter(i).state==STATE_COMPLETE,settings);
  if(changed!=Change::None)output(i);
  else if(prev!=c.phase)++revision;
  if(c.phase==Phase::Contact){
    if(!c.validContact)meter(i).est_charge_phase="自動解除保留";
    else if(uint32_t(millis()-c.since)<c.holdMs())meter(i).est_charge_phase="一旦停止中";
    else meter(i).est_charge_phase="完了判定待ち";
  }
}
inline String status(int lane);
inline String status(int lane){
  const Channel& c=channels[lane];
  String msg=c.car<0?String(""):String(c.car==0?"T1　":"T2　");
  if(c.phase==Phase::Released){
    if(c.car<0)return String("手動解除・列車通過後に手動でONにしてください");
    msg+=c.cause==Change::Skip?"充電不要・給電解除":c.cause==Change::Complete?"充電完了・給電解除":"手動解除";
    return msg+String(lane?"　32番を確認後に再待機":"　22番を確認後に再待機");
  }
  if(c.phase==Phase::Off)return String(lane?"次の31番検知で給電ON":"次の21番検知で給電ON");
  if(!meterOK[lane])return String("電流計を確認してください");
  if(c.phase==Phase::Ready&&c.lowContact)return msg+"受電検知値未満・自動解除保留";
  if(c.phase==Phase::Ready)return String(lane?"31番と32番の中間":"21番と22番の中間");
  if(!c.validContact)return msg+"自動解除保留・列車位置、電圧、電流を確認";
  msg+=String(c.snapshotMV/1000.0f,3)+" V / "+String(c.active.cv/100.0f,2)+" V　";
  if(uint32_t(millis()-c.since)<c.holdMs())return msg+"一旦停止中";
  return msg+"充電中　150〜"+String(c.endCurrent()-1)+" mAで"+String(c.endTime())+"秒待ち";
}
inline bool local();
inline bool local(){
  return server.client().localIP()==local_ip && (server.hostHeader()==local_ip.toString() || server.hostHeader()==local_ip.toString()+":80");
}
inline void noCache();
inline void noCache(){
  server.sendHeader("Cache-Control","no-store");
  server.sendHeader("X-Frame-Options","DENY");
}
inline void reject(int code,const char* cause);
inline void reject(int code,const char* cause){
  noCache();server.send(code,"text/plain; charset=utf-8",cause);
}
inline void page();
inline void page(){
  if(!local()){reject(403,"AP only");return;}
  noCache();server.send_P(200,"text/html; charset=utf-8",CHARGE_SCREEN);
}
inline void settingsPage();
inline void settingsPage(){
  if(!local()){reject(403,"AP only");return;}
  noCache();server.send_P(200,"text/html; charset=utf-8",CHARGE_SCREEN);
}
inline void state();
inline void state(){
  if(!local()){reject(403,"AP only");return;}
  const Trains t=copyTrains();const uint32_t now=millis();
  const bool fresh=t.fresh(now);
  String j;j.reserve(1300);
  j="{\"app\":\"ChargePanel_360\",\"key\":\"";j+=key;
  j+="\",\"rev\":";j+=String(revision);
  j+=",\"limit\":";j+=String(settings.cv);
  j+=",\"startMA\":";j+=String(settings.startMA);
  j+=",\"stopSec\":";j+=String(settings.stopSec);
  j+=",\"endMA1\":";j+=String(settings.endMA[0]);
  j+=",\"endSec1\":";j+=String(settings.endSec[0]);
  j+=",\"endMA2\":";j+=String(settings.endMA[1]);
  j+=",\"endSec2\":";j+=String(settings.endSec[1]);
  j+=",\"writable\":";j+=(writable?"true":"false");
  j+=",\"station\":";j+=(fresh?"true":"false");
  j+=",\"sin\":";j+=String(fresh?t.in:0);
  j+=",\"sout\":";j+=String(fresh?t.out:0);
  j+=",\"sig\":";j+=String(fresh&&t.pos[1]==10&&uint32_t(now-t.signalAt)<75000?t.signal:0);
  j+=",\"trains\":[";
  for(int i=0;i<2;i++){
    const Sample& v=t.volts[i];
    if(i)j+=",";
    j+="{\"pos\":";j+=String(t.pos[i]);j+=",\"speed\":";j+=String(t.speed[i]);
    j+=",\"mv\":";j+=String(v.mV);j+=",\"age\":";
    j+=(v.valid?String(uint32_t(now-v.timeMs)):String("null"));
    j+=",\"need\":";j+=String(int(v.compare(settings.cv,now)));j+="}";
  }
  j+="],\"pads\":[";
  for(int i=0;i<2;i++){
    if(i)j+=",";
    j+="{\"st\":";j+=String(int(meter(i).state));j+=",\"ma\":";j+=String(rawmA[i],0);
    j+=",\"ok\":";j+=(meterOK[i]?"true":"false");j+=",\"on\":";j+=(channels[i].enabled()?"true":"false");
    j+=",\"car\":";j+=String(channels[i].phase==Phase::Contact?channels[i].car+1:0);
    j+=",\"note\":\"";j+=status(i);j+="\"}";
  }
  j+="]}";noCache();server.send(200,"application/json",j);
}
inline bool readParam(const char* name,uint16_t& dest);
inline bool readParam(const char* name,uint16_t& dest){
  uint32_t num;
  if(!parseUnsigned(server.arg(name).c_str(),num)||num>65535u)return false;
  dest=static_cast<uint16_t>(num);
  return true;
}
inline bool save(const Settings& next);
inline bool save(const Settings& next){
  if(!next.valid()){reject(400,"invalid settings");return false;}
  if(!memcmp(&next,&settings,sizeof settings))return true;
  if(!writable||prefs.putBytes("rules1",&next,sizeof next)!=sizeof next){
    reject(503,"cannot save");return false;
  }
  settings=next;
  ++revision;
  return true;
}
inline void set();
inline void set(){
  // Accept only the AP page, a current transaction revision and explicit target values.
  if(!local()||server.header("Origin")!=String("http://")+local_ip.toString()||
     key.length()<32||server.header("X-Charge-Key")!=key){reject(403,"AP page only");return;}
  uint32_t rev=0,v=0;
  const bool batch=server.arg("field")=="rules";
  if(server.args()!=(batch?9:3)||!parseUnsigned(server.arg("rev").c_str(),rev)){reject(400,"bad arguments");return;}
  if(rev!=revision){reject(409,"refresh");return;}
  if(batch){
    Settings next;
    if(!readParam("limit",next.cv)||!readParam("startMA",next.startMA)||
       !readParam("stopSec",next.stopSec)||!readParam("endMA1",next.endMA[0])||
       !readParam("endSec1",next.endSec[0])||!readParam("endMA2",next.endMA[1])||
       !readParam("endSec2",next.endSec[1])){
      reject(400,"invalid numbers");return;
    }
    if(save(next))state();
    return;
  }
  const Action action=validate(server.arg("field").c_str(),server.arg("value").c_str(),v);
  if(action==Action::Reject){reject(400,"invalid target");return;}
  if(action==Action::SetLimit){
    Settings next=settings;next.cv=uint16_t(v);
    if(!save(next))return;
  }else{
    const int i=action==Action::U1?0:1;
    if(channels[i].enabled()!=(v==1)){
      const Trains t=copyTrains();
      if(!channels[i].set(v==1,i,t,millis())){reject(423,"wait for stop");return;}
      output(i);
    }
  }
  state();
}
inline void begin();
inline void begin(){
  writable=prefs.begin("chargePanel",false);
  if(writable&&prefs.getBytesLength("rules1")==sizeof(Settings)){
    Settings saved;
    if(prefs.getBytes("rules1",&saved,sizeof saved)==sizeof saved&&saved.valid())settings=saved;
  }
  char token[33];
  snprintf(token,sizeof token,"%08lx%08lx%08lx%08lx",(unsigned long)esp_random(),(unsigned long)esp_random(),(unsigned long)esp_random(),(unsigned long)esp_random());
  key=token;
  server.collectHeaders(keys,2);
  server.on("/charge",HTTP_GET,page);
  server.on("/charge/settings",HTTP_GET,settingsPage);
  server.on("/charge/state",HTTP_GET,state);
  server.on("/charge/set",HTTP_POST,set);
}
}

// ESP-NOW データ受信コールバック
void OnDataRecv(const esp_now_recv_info *info, const uint8_t *incomingData, int len) {
  if (len < int(sizeof(CombinedPayload))) return;
  memcpy(&incomingPack, incomingData, sizeof(CombinedPayload));

  panel::received(incomingPack);
  uint8_t h = incomingPack.header;
  uint8_t t = incomingPack.data88;

  if (h == 98) {
    // ---- Train2 (header=98) ----
    train2Signal = incomingPack.fb_light4;
    if (t == 88) {
      if (incomingPack.voltage > 0.01) lastKnownVoltage2 = incomingPack.voltage;
    } else if (t == 85) {
      lastKnownCurrent2 = incomingPack.voltage;
    }
  } else if ((h == 99 || h == 97) && (t == 88 || t == 85 || t == 77 || t == 66)) {
    // ---- Train1 / 運行データ ----
    stationData = incomingPack;

    if (t == 77 || t == 66) {
      lastKnownDelay = stationData.voltage;
    } else if (t == 88) {
      if (stationData.voltage > 0.01) lastKnownVoltage = stationData.voltage;
    } else if (t == 85) {
      lastKnownCurrent = stationData.voltage;
    }
  }
}

// --- HTML WebUI (左：運行モニタ＋信号機 / 中：実測モニタ1,2 / 右：充電モニタ1,2＋ON/OFFボタン) ---
const char HTML_CONTENT[] PROGMEM = 
  "\n"
  "<!DOCTYPE html>\n"
  "<html>\n"
  "<head>\n"
  "    <meta charset=\"utf-8\">\n"
  "    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
  "    <title>統合列車モニタリングシステム</title>\n"
  "    <style>\n"
  "        body { font-family: Arial, sans-serif; text-align: center; background: #121212; color: #fff; margin: 0; padding: 10px; }\n"
  "        h2 { color: #00e676; margin: 10px 0 15px 0; font-size: 1.5em; }\n"
  "\n"
  "        .grid-container {\n"
  "          display: flex;\n"
  "          flex-wrap: wrap;\n"
  "          justify-content: center;\n"
  "          gap: 12px;\n"
  "          max-width: 1250px;\n"
  "          margin: 0 auto;\n"
  "        }\n"
  "        .col-block {\n"
  "          background: #1a1a1a;\n"
  "          border-radius: 12px;\n"
  "          padding: 12px;\n"
  "          flex: 1 1 320px;\n"
  "          max-width: 380px;\n"
  "          border: 1px solid #333;\n"
  "          box-shadow: 0 4px 8px rgba(0,0,0,0.4);\n"
  "          box-sizing: border-box;\n"
  "          text-align: left;\n"
  "        }\n"
  "\n"
  "        .col-title {\n"
  "          font-size: 1.15em;\n"
  "          font-weight: bold;\n"
  "          margin-bottom: 12px;\n"
  "          padding-bottom: 6px;\n"
  "          border-bottom: 2px solid #333;\n"
  "          text-align: center;\n"
  "        }\n"
  "        .title-left { color: #ab47bc; border-color: #ab47bc; }\n"
  "        .title-mid  { color: #ffb74d; border-color: #ffb74d; }\n"
  "        .title-right{ color: #4fc3f7; border-color: #4fc3f7; }\n"
  "\n"
  "        .sub-section {\n"
  "          background: #242424;\n"
  "          border-radius: 8px;\n"
  "          padding: 10px;\n"
  "          margin-bottom: 10px;\n"
  "        }\n"
  "        .sub-header {\n"
  "          display: flex;\n"
  "          justify-content: space-between;\n"
  "          align-items: center;\n"
  "          margin-bottom: 6px;\n"
  "        }\n"
  "        .sub-title {\n"
  "          font-size: 0.9em;\n"
  "          font-weight: bold;\n"
  "          color: #00e676;\n"
  "        }\n"
  "        .btn-toggle {\n"
  "          border: none;\n"
  "          border-radius: 6px;\n"
  "          padding: 5px 10px;\n"
  "          font-size: 0.8em;\n"
  "          font-weight: bold;\n"
  "          cursor: pointer;\n"
  "          color: #fff;\n"
  "        }\n"
  "        .btn-toggle:hover { opacity: 0.85; }\n"
  "        .btn-on  { background: #00c853; }\n"
  "        .btn-off { background: #d32f2f; }\n"
  "\n"
  "        .status { font-size: 0.9em; padding: 6px; border-radius: 6px; font-weight: bold; text-align: center; margin-bottom: 6px; }\n"
  "        .idle { background: #333; color: #aaa; }\n"
  "        .charging { background: #ff9800; color: #fff; }\n"
  "        .complete { background: #4caf50; color: #fff; }\n"
  "\n"
  "        .card { background: #1a1a1a; border-radius: 6px; padding: 6px 10px; margin: 4px 0; display: flex; justify-content: space-between; align-items: center; border: 1px solid #33"
  "3; }\n"
  "        .label { font-size: 0.8em; color: #aaa; }\n"
  "        .value { font-size: 1.1em; font-weight: bold; color: #38ef7d; text-align: right; font-family: monospace; }\n"
  "        .unit { font-size: 0.7em; color: #fff; }\n"
  "        .sub-info { font-size: 0.75em; color: #ffb74d; margin-top: 4px; text-align: center; }\n"
  "\n"
  "        .sig-box { display:flex; justify-content:space-around; align-items:center; background:#111; padding:8px; border-radius:8px; border:1px solid #444; margin-top:6px; width:100"
  "%; box-sizing:border-box; }\n"
  "        .lamp { width:24px; height:24px; border-radius:50%; border:2px solid #555; transition:0.2s; }\n"
  "        .lamp.red { background:#4a151b; }\n"
  "        .lamp.yellow { background:#4a4215; }\n"
  "        .lamp.green { background:#124227; }\n"
  "        .lamp.red.on { background:#ff1744; border-color:#fff; box-shadow:0 0 15px #ff1744; }\n"
  "        .lamp.yellow.on { background:#ffea00; border-color:#fff; box-shadow:0 0 15px #ffea00; }\n"
  "        .lamp.green.on { background:#00e676; border-color:#fff; box-shadow:0 0 15px #00e676; }\n"
  "        .sig-text { font-size:0.85em; font-weight:bold; }\n"
  "    </style>\n"
  "</head>\n"
  "<body>\n"
  "  <nav style=\"font-size:18px;padding:10px\"><a style=\"color:#a6dcff\" href=\"/charge\">充電操作</a>　<a style=\"color:#a6dcff\" href=\"/charge/settings\">給電開始・終了の設定</a></nav>\n"
  "  <h2>🚆 運行・実測・充電 統合モニター</h2>\n"
  "\n"
  "  <div class=\"grid-container\">\n"
  "\n"
  "    <!-- 左：運行モニタ＋信号機 -->\n"
  "    <div class=\"col-block\" style=\"display: flex; flex-direction: column; justify-content: space-between;\">\n"
  "      <div>\n"
  "        <div class=\"col-title title-left\">🚦 運行状況モニタ</div>\n"
  "\n"
  "        <div class=\"card\"><span class=\"label\">Train Spd1:</span><span class=\"value\" id=\"d1\">-</span></div>\n"
  "        <div class=\"card\"><span class=\"label\">Train Spd2:</span><span class=\"value\" id=\"d3\">-</span></div>\n"
  "        <div class=\"card\"><span class=\"label\">Train Spd3:</span><span class=\"value\" id=\"d5\">-</span></div>\n"
  "        <div class=\"card\"><span class=\"label\">Train Spd4:</span><span class=\"value\" id=\"d7\">-</span></div>\n"
  "\n"
  "        <div class=\"card\"><span class=\"label\">Train1 / 2 位置:</span><span class=\"value\"><span id=\"d9\">-</span> / <span id=\"d10\">-</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">Train3 / 4 位置:</span><span class=\"value\"><span id=\"d11\">-</span> / <span id=\"d12\">-</span></span></div>\n"
  "\n"
  "        <div class=\"card\"><span class=\"label\">SIn / SOut:</span><span class=\"value\" id=\"custom_status\">- / -</span></div>\n"
  "        <div class=\"card\"><span class=\"label\">Counter / StartBtn:</span><span class=\"value\"><span id=\"d17\">-</span> / <span id=\"d18\">-</span></span></div>\n"
  "\n"
  "        <div class=\"card\" style=\"flex-direction:column;align-items:stretch\">\n"
  "          <div style=\"display:flex;justify-content:space-between;align-items:center\">\n"
  "            <span class=\"label\">Train2 車載信号認識:</span>\n"
  "            <span class=\"sig-text\" id=\"sig_label\" style=\"color:#aaa\">⚪ 信号なし</span>\n"
  "          </div>\n"
  "          <div class=\"sig-box\">\n"
  "            <div class=\"lamp red\" id=\"lamp_r\"></div>\n"
  "            <div class=\"lamp yellow\" id=\"lamp_y\"></div>\n"
  "            <div class=\"lamp green\" id=\"lamp_g\"></div>\n"
  "          </div>\n"
  "        </div>\n"
  "      </div>\n"
  "\n"
  "      <div style=\"margin-top: 10px;\">\n"
  "        <div class=\"sub-section\" style=\"margin-bottom:0;\">\n"
  "          <div class=\"sub-title\" style=\"font-size:0.8em; margin-bottom:6px;\">ST1 / ST2 状態</div>\n"
  "          <div id=\"st_box_0\" class=\"status idle\" style=\"font-size:0.8em; padding:4px; margin-bottom:4px;\">ST1: 待機中</div>\n"
  "          <div id=\"st_box_1\" class=\"status idle\" style=\"font-size:0.8em; padding:4px; margin-bottom:0;\">ST2: 待機中</div>\n"
  "        </div>\n"
  "      </div>\n"
  "    </div>\n"
  "\n"
  "    <!-- 中：実測モニタ (Train 1 & Train 2) -->\n"
  "    <div class=\"col-block\">\n"
  "      <div class=\"col-title title-mid\">📱 実測モニタ (Train 1, 2)</div>\n"
  "\n"
  "      <div class=\"sub-section\">\n"
  "        <div class=\"sub-header\"><div class=\"sub-title\">🚆 Train 1 実測値</div></div>\n"
  "        <div class=\"card\"><span class=\"label\">実測電圧</span><span class=\"value\"><span id=\"tr_v_0\">0.00</span> <span class=\"unit\">V</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">実測電流</span><span class=\"value\"><span id=\"tr_i_0\">0.0</span> <span class=\"unit\">mA</span></span></div>\n"
  "      </div>\n"
  "\n"
  "      <div class=\"sub-section\" style=\"margin-bottom:0;\">\n"
  "        <div class=\"sub-header\"><div class=\"sub-title\">🚆 Train 2 実測値</div></div>\n"
  "        <div class=\"card\"><span class=\"label\">実測電圧</span><span class=\"value\"><span id=\"tr_v_1\">0.00</span> <span class=\"unit\">V</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">実測電流</span><span class=\"value\"><span id=\"tr_i_1\">0.0</span> <span class=\"unit\">mA</span></span></div>\n"
  "      </div>\n"
  "    </div>\n"
  "\n"
  "    <!-- 右：充電モニタ (ST1(U1) & ST2(U3) の充電・推測データ + ON/OFFボタン) -->\n"
  "    <div class=\"col-block\">\n"
  "      <div class=\"col-title title-right\">⚡ 充電モニタ (ST 1, 2 推測)</div>\n"
  "\n"
  "      <div class=\"sub-section\">\n"
  "        <div class=\"sub-header\">\n"
  "          <div class=\"sub-title\">⚡ Station 1 給電・推測</div>\n"
  "          <button id=\"btn_chg_0\" class=\"btn-toggle btn-on\" onclick=\"toggleCharge(0)\">#1 (U1): ON</button>\n"
  "        </div>\n"
  "        <div class=\"card\"><span class=\"label\">供給電圧</span><span class=\"value\"><span id=\"v_0\">0.00</span> <span class=\"unit\">V</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">充電電流</span><span class=\"value\"><span id=\"i_0\">0.0</span> <span class=\"unit\">mA</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">消費電力</span><span class=\"value\"><span id=\"p_0\">0.0</span> <span class=\"unit\">mW</span></span></div>\n"
  "        <div class=\"sub-info\" id=\"phase_0\">⚪ 未接続 / 待機中</div>\n"
  "      </div>\n"
  "\n"
  "      <div class=\"sub-section\" style=\"margin-bottom:0;\">\n"
  "        <div class=\"sub-header\">\n"
  "          <div class=\"sub-title\">⚡ Station 2 給電・推測</div>\n"
  "          <button id=\"btn_chg_1\" class=\"btn-toggle btn-on\" onclick=\"toggleCharge(1)\">#2 (U3): ON</button>\n"
  "        </div>\n"
  "        <div class=\"card\"><span class=\"label\">供給電圧</span><span class=\"value\"><span id=\"v_1\">0.00</span> <span class=\"unit\">V</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">充電電流</span><span class=\"value\"><span id=\"i_1\">0.0</span> <span class=\"unit\">mA</span></span></div>\n"
  "        <div class=\"card\"><span class=\"label\">消費電力</span><span class=\"value\"><span id=\"p_1\">0.0</span> <span class=\"unit\">mW</span></span></div>\n"
  "        <div class=\"sub-info\" id=\"phase_1\">⚪ 未接続 / 待機中</div>\n"
  "      </div>\n"
  "    </div>\n"
  "\n"
  "  </div>\n"
  "\n"
  "  <script>\n"
  "    function updateChargeButton(idx, enabled) {\n"
  "      const btn = document.getElementById('btn_chg_' + idx);\n"
  "      const label = (idx === 0) ? '#1 (U1)' : '#2 (U3)';\n"
  "      if (enabled) {\n"
  "        btn.innerText = label + ': ON';\n"
  "        btn.className = 'btn-toggle btn-on';\n"
  "      } else {\n"
  "        btn.innerText = label + ': OFF';\n"
  "        btn.className = 'btn-toggle btn-off';\n"
  "      }\n"
  "    }\n"
  "\n"
  "    async function toggleCharge(idx) {\n"
  "      const b=document.getElementById('btn_chg_'+idx);\n"
  "      if (b.disabled) return;\n"
  "      b.disabled=true;\n"
  "      try {\n"
  "        const d=await (await fetch('/charge/state',{cache:'no-store'})).json();\n"
  "        const field=idx===0?'U1':'U2',value=d.pads[idx].on?'0':'1';\n"
  "        if (!confirm(field+' の給電を'+(value==='1'?'ON':'OFF')+'にします。車両が停止または発車する可能性があります。'))return;\n"
  "        const r=await fetch('/charge/set',{method:'POST',headers:{'X-Charge-Key':d.key},\n"
  "          body:new URLSearchParams({field,value,rev:String(d.rev)})});\n"
  "        if(!r.ok)throw Error('not applied');\n"
  "        const s=await r.json();\n"
  "        updateChargeButton(0,s.pads[0].on);updateChargeButton(1,s.pads[1].on);\n"
  "      }catch(e){alert('操作を確認できません。列車と給電状態を確認してください。')}\n"
  "      finally{b.disabled=false}\n"
  "    }\n"
  "\n"
  "    function updateStationBox(idx, st) {\n"
  "      document.getElementById('v_' + idx).innerText = st.v.toFixed(2);\n"
  "      document.getElementById('i_' + idx).innerText = st.i.toFixed(1);\n"
  "      document.getElementById('p_' + idx).innerText = st.p.toFixed(1);\n"
  "      document.getElementById('phase_' + idx).innerText = st.bphase;\n"
  "\n"
  "      const box = document.getElementById('st_box_' + idx);\n"
  "      const stName = (idx === 0) ? 'ST1' : 'ST2';\n"
  "      if (st.st === 1) {\n"
  "        box.innerText = stName + \": ⚡ 充電中\";\n"
  "        box.className = \"status charging\";\n"
  "      } else if (st.st === 2) {\n"
  "        box.innerText = stName + \": ✅ 充電完了\";\n"
  "        box.className = \"status complete\";\n"
  "      } else {\n"
  "        box.innerText = stName + \": ⚪ 待機中\";\n"
  "        box.className = \"status idle\";\n"
  "      }\n"
  "    }\n"
  "\n"
  "    function updateUI(data) {\n"
  "      document.getElementById('d1').innerText  = data.d1;\n"
  "      document.getElementById('d3').innerText  = data.d3;\n"
  "      document.getElementById('d5').innerText  = data.d5;\n"
  "      document.getElementById('d7').innerText  = data.d7;\n"
  "      document.getElementById('d9').innerText  = data.d9;\n"
  "      document.getElementById('d10').innerText = data.d10;\n"
  "      document.getElementById('d11').innerText = data.d11;\n"
  "      document.getElementById('d12').innerText = data.d12;\n"
  "      document.getElementById('d17').innerText = data.d17;\n"
  "      document.getElementById('d18').innerText = data.d18;\n"
  "\n"
  "      var sinVal = data.d13;\n"
  "      var soutVal = data.d14;\n"
  "      if (sinVal == 1) sinVal = \"SUB\"; else if (sinVal == 2 || sinVal == 0) sinVal = \"MAIN\";\n"
  "      if (soutVal == 1) soutVal = \"SUB\"; else if (soutVal == 2 || soutVal == 0) soutVal = \"MAIN\";\n"
  "      document.getElementById('custom_status').innerText = sinVal + \" / \" + soutVal;\n"
  "\n"
  "      const lr = document.getElementById('lamp_r');\n"
  "      const ly = document.getElementById('lamp_y');\n"
  "      const lg = document.getElementById('lamp_g');\n"
  "      const st = document.getElementById('sig_label');\n"
  "      lr.classList.remove('on');\n"
  "      ly.classList.remove('on');\n"
  "      lg.classList.remove('on');\n"
  "      if (data.sig2 === 1) {\n"
  "        lr.classList.add('on');\n"
  "        st.innerText = '🔴 赤 (自動ストップ中)';\n"
  "        st.style.color = '#ff5252';\n"
  "      } else if (data.sig2 === 2) {\n"
  "        ly.classList.add('on');\n"
  "        st.innerText = '🟡 黄 (解除 / 制御任せ)';\n"
  "        st.style.color = '#ffd740';\n"
  "      } else if (data.sig2 === 3) {\n"
  "        lg.classList.add('on');\n"
  "        st.innerText = '🟢 青 (解除 / 制御任せ)';\n"
  "        st.style.color = '#69f0ae';\n"
  "      } else {\n"
  "        st.innerText = '⚪ 信号なし (制御任せ)';\n"
  "        st.style.color = '#aaa';\n"
  "      }\n"
  "\n"
  "      document.getElementById('tr_v_0').innerText = data.tr1_v.toFixed(2);\n"
  "      document.getElementById('tr_i_0').innerText = data.tr1_i.toFixed(1);\n"
  "      document.getElementById('tr_v_1').innerText = data.tr2_v.toFixed(2);\n"
  "      document.getElementById('tr_i_1').innerText = data.tr2_i.toFixed(1);\n"
  "\n"
  "      updateStationBox(0, data.st1);\n"
  "      updateStationBox(1, data.st2);\n"
  "\n"
  "      updateChargeButton(0, data.chg0);\n"
  "      updateChargeButton(1, data.chg1);\n"
  "    }\n"
  "\n"
  "    setInterval(() => {\n"
  "      fetch('/data')\n"
  "        .then(res => res.json())\n"
  "        .then(data => updateUI(data))\n"
  "        .catch(err => console.error(err));\n"
  "    }, 500);\n"
  "  </script>\n"
  "</body>\n"
  "</html>\n";

void estimateBatteryStatus(int id, StationData &sd, float raw_current_mA, float power_mW) {
  bool enabled = (id == 0) ? chargeEnabled0 : chargeEnabled1;
  if (!enabled) {
    sd.est_charge_phase = "🛑 給電OFF (停止中)";
    return;
  }
  if (sd.state == STATE_IDLE) {
    sd.est_charge_phase = "⚪ 未接続 / 待機中";
    return;
  }
  if (sd.state == STATE_COMPLETE) {
    sd.est_charge_phase = "✅ 電流で完了判定";
    return;
  }
  if (raw_current_mA >= 900.0) {
    sd.est_charge_phase = "⚡ 急速充電中 (CCモード)";
  } else {
    sd.est_charge_phase = "🔋 仕上げ充電中 (CVモード)";
  }
}

void handleRoot() { server.send(200, "text/html", HTML_CONTENT); }

void handleData() {
  String json = "{";
  json += "\"d1\":" + String(stationData.train1_speed) + ",";
  json += "\"d3\":" + String(stationData.train2_speed) + ",";
  json += "\"d5\":" + String(stationData.train3_speed) + ",";
  json += "\"d7\":" + String(stationData.train4_speed) + ",";
  json += "\"d9\":" + String(stationData.train1_poji) + ",";
  json += "\"d10\":" + String(stationData.train2_poji) + ",";
  json += "\"d11\":" + String(stationData.train3_poji) + ",";
  json += "\"d12\":" + String(stationData.train4_poji) + ",";
  json += "\"d13\":" + String(stationData.Data5_SIn) + ",";
  json += "\"d14\":" + String(stationData.Data6_SOut) + ",";
  json += "\"d17\":" + String(stationData.ctr) + ",";
  json += "\"d18\":" + String(stationData.startbutton) + ",";
  json += "\"sig2\":" + String(train2Signal) + ",";
  json += "\"tr1_v\":" + String(lastKnownVoltage) + ",";
  json += "\"tr1_i\":" + String(lastKnownCurrent) + ",";
  json += "\"tr2_v\":" + String(lastKnownVoltage2) + ",";
  json += "\"tr2_i\":" + String(lastKnownCurrent2) + ",";
  json += "\"chg0\":" + String(chargeEnabled0 ? "true" : "false") + ",";
  json += "\"chg1\":" + String(chargeEnabled1 ? "true" : "false") + ",";
  json += "\"st1\":{\"v\":" + String(stData0.busVoltage) + ",\"i\":" + String(stData0.displaymA) + ",\"p\":" + String(stData0.powerMW) + ",\"bphase\":\"" + stData0.est_charge_phase + "\",\"st\":" + String(stData0.state) + "},";
  json += "\"st2\":{\"v\":" + String(stData1.busVoltage) + ",\"i\":" + String(stData1.displaymA) + ",\"p\":" + String(stData1.powerMW) + ",\"bphase\":\"" + stData1.est_charge_phase + "\",\"st\":" + String(stData1.state) + "}";
  json += "}";
  server.send(200, "application/json", json);
}

void sendCommandToTrain(uint8_t station_id, uint8_t cmd, float v, float i) {
  CombinedPayload sendPack;
  memset(&sendPack, 0, sizeof(sendPack));
  sendPack.header = 99;
  sendPack.data88 = cmd;
  sendPack.voltage = v;
  esp_now_send(trainMacAddress, (uint8_t *)&sendPack, sizeof(sendPack));
}

void setup() {
  Serial.begin(115200);

  pinMode(CHARGE_EN_1_PIN, OUTPUT);
  pinMode(CHARGE_EN_2_PIN, OUTPUT);
  applyChargePinState(0);
  applyChargePinState(1);

  Wire.begin(SDA_PIN, SCL_PIN);
  panel::meterReady[0]=ina219_1.begin();
  panel::meterReady[1]=ina219_2.begin();

  WiFi.mode(WIFI_AP_STA);
  WiFi.softAPConfig(local_ip, gateway, subnet);
  WiFi.softAP(ap_ssid, ap_password, 1);

  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(OnDataRecv);
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, trainMacAddress, 6);
    peerInfo.channel = 1;
    peerInfo.encrypt = false;
    esp_now_add_peer(&peerInfo);
  }

  server.on("/", handleRoot);
  server.on("/data", handleData);
  panel::begin();
  server.begin();
}

void processStation(int id, StationData &sd, Adafruit_INA219 &ina) {
  // 電流値がマイナスで読まれるため符号反転して扱う
  if(!panel::meterReady[id]){
    sd.completeTimer=0;sd.est_charge_phase="電流計を確認";panel::sample(id,false,0);return;
  }
  const uint32_t tickMs=millis();
  if(uint32_t(tickMs-panel::lastReading[id])>1250){
    sd.completeTimer=0;panel::channels[id].lowContact=false;
    if(panel::channels[id].phase==chargepanel::Phase::Contact)
      panel::channels[id].validContact=false;
  }
  panel::lastReading[id]=tickMs;
  const auto& rules=panel::rule(id);
  float raw_current_mA = -ina.getCurrent_mA();
  const bool currentOK=ina.success() && isfinite(raw_current_mA);
  sd.busVoltage = ina.getBusVoltage_V();
  const bool meterValid=currentOK && ina.success() && isfinite(sd.busVoltage);
  if(!meterValid){
    sd.busVoltage=0;sd.displaymA=0;sd.powerMW=0;sd.completeTimer=0;
    sd.est_charge_phase="電流計を確認";
    panel::sample(id,false,0);
    return;
  }

  Serial.printf("ST%d V=%.2fV, raw_I=%.2fmA\n", id + 1, sd.busVoltage, raw_current_mA);

  if (raw_current_mA < DISPLAY_START_THRESHOLD_MA) {
    sd.displaymA = 0.0;
    sd.powerMW   = 0.0;
  } else {
    sd.displaymA = raw_current_mA;
    sd.powerMW   = sd.busVoltage * raw_current_mA;
  }

  bool enabled = (id == 0) ? chargeEnabled0 : chargeEnabled1;
  if (!enabled) {
    sd.state = STATE_IDLE;
    sd.completeTimer = 0;
    estimateBatteryStatus(id, sd, raw_current_mA, sd.powerMW);
    panel::sample(id,true,raw_current_mA);
    return;
  }

  switch (sd.state) {
    case STATE_IDLE:
      if (raw_current_mA >= rules.startMA) {
        sd.state = STATE_CHARGING;
        sd.completeTimer = 0;
        sendCommandToTrain(id, 1, sd.busVoltage, sd.displaymA);
      }
      break;

    case STATE_CHARGING:
      if (raw_current_mA < panel::channels[id].endCurrent() && raw_current_mA >= LEAVE_THRESHOLD_MA) {
        if (sd.completeTimer == 0) {
          sd.completeTimer = millis();
        } else if (millis() - sd.completeTimer >= 1000UL * panel::channels[id].endTime()) {
          sd.state = STATE_COMPLETE;
          sendCommandToTrain(id, 2, sd.busVoltage, sd.displaymA);
        }
      } else {
        sd.completeTimer = 0;
      }

      if (raw_current_mA < LEAVE_THRESHOLD_MA) {
        sd.state = STATE_IDLE;
        sd.completeTimer = 0;
        sendCommandToTrain(id, 0, sd.busVoltage, sd.displaymA);
      }
      break;

    case STATE_COMPLETE:
      if (raw_current_mA < LEAVE_THRESHOLD_MA) {
        sd.state = STATE_IDLE;
        sd.completeTimer = 0;
        sendCommandToTrain(id, 0, sd.busVoltage, sd.displaymA);
      }
      break;
  }

  estimateBatteryStatus(id, sd, raw_current_mA, sd.powerMW);
  panel::sample(id,true,raw_current_mA);
}

void loop() {
  static uint32_t lastSample = 0;
  static bool first = true;
  const uint32_t now=millis();
  if(first || uint32_t(now-lastSample)>=500){
    first=false;lastSample=now;
    processStation(0, stData0, ina219_1);
    processStation(1, stData1, ina219_2);
  }
  server.handleClient();
  delay(2);
}
