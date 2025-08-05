#include <Wire.h>
#include <TinyGPS++.h>
#include <HardwareSerial.h>
#include <HMC5883L.h>
#include <MPU9250_asukiaaa.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>
#include <SimpleKalmanFilter.h>

SimpleKalmanFilter kalX(1.0f, 4.0f, 4.0f);
SimpleKalmanFilter kalY(1.0f, 4.0f, 4.0f);
double lastEstX = 0, lastEstY = 0;

float xEst[4] = {0, 0, 0, 0};
float P[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
float Q[4] = {0.02, 0.02, 0.1, 0.1};
float Rgps = 2.0f;

double lat0 = 0, lon0 = 0;
const double DEG_TO_M_LAT = 111132.954;
inline double degLon2m(double dLon, double latDeg) { return dLon * 111319.9 * cos(radians(latDeg)); }
inline double m2degLon(double m, double latDeg) { return m / (111319.9 * cos(radians(latDeg))); }

#define PIN_BTN_START 12
#define PIN_BTN_STOP  13
#define IN1 27
#define IN2 26
#define IN3 25
#define IN4 33
#define ENA 14
#define ENB 32

const int   BASE_PWM        = 255;
const int   BASE_PWM_NEAR   = 255;
const int   MAX_DIFF_PWM    = 255;
const int   MIN_DIFF_PWM    = 30;
const int   MIN_PWM         = 80;
const float ANGLE_DEAD_BAND = 5.0f;
const float ROTATE_THRESH   = 135.0f;
const float SLOW_DIST_M     = 3.0f;
const float STOP_DIST_M     = 1.5f;
const float ALPHA_ERR       = 0.25f;
const float MAX_HDOP        = 100.0f;
const uint16_t CTRL_PERIOD_MS = 20;

const int PWM_FREQ = 5000, PWM_RESOLUTION = 8, CHANNEL_A = 0, CHANNEL_B = 1;
int basePwmCur = BASE_PWM;

double TARGET_LAT = 10.762700;
double TARGET_LON = 106.660300;

float compYaw = 0.0;
const float alphaComp = 0.98; // Hệ số lọc (98% từ gyro, 2% từ magnetometer)
unsigned long lastYawUpdate = 0;

const char* ssid     = "Bin Bo";
const char* password = "Thanh21";

HardwareSerial gpsSerial(1);
TinyGPSPlus gps;
HMC5883L compass;
MPU9250_asukiaaa imu;
WebServer server(80);

bool  started      = false;
float smoothErr    = 0;
float currentYaw   = 0;
float navBearing   = 0;
float navDistance  = 9999;
unsigned long lastCtrlMs = 0, lastLocSentMs = 0;

const int MA_N = 8;
float mxBuf[MA_N] = {0}, myBuf[MA_N] = {0};
int   mIdx = 0;

#define GPS_BUF 7
double latBuf[GPS_BUF] = {0}, lonBuf[GPS_BUF] = {0};
uint8_t bufIdx = 0, bufCnt = 0;

double filtLat = 0, filtLon = 0;

float rawYaw = 0;
float magYawDeg = 0;
float gyroZ = 0;
float accelX = 0, accelY = 0;

template<typename T>
T median7(T* a, uint8_t n) {
    T t[GPS_BUF];
    memcpy(t, a, n * sizeof(T));
    for (uint8_t i = 0; i < n - 1; i++)
        for (uint8_t j = i + 1; j < n; j++)
            if (t[i] > t[j]) { T x = t[i]; t[i] = t[j]; t[j] = x; }
    return t[n / 2];
}
float normalize360(float a){while(a<0)a+=360;while(a>=360)a-=360;return a;}
float normalize180(float a) { while (a > 180)a -= 360; while (a < -180)a += 360; return a; }
float angleDiff(float a, float b) { float d = normalize360(a) - normalize360(b); if (d > 180)d -= 360; if (d < -180)d += 360; return d; }
float haversine(double lat1, double lon1, double lat2, double lon2) {
    const double R = 6371000.0; double dLat = radians(lat2 - lat1), dLon = radians(lon2 - lon1);
    double h = sin(dLat / 2) * sin(dLat / 2) + cos(radians(lat1)) * cos(radians(lat2)) * sin(dLon / 2) * sin(dLon / 2);
    return 2 * R * atan2(sqrt(h), sqrt(1 - h));
}
float bearing(double lat1, double lon1, double lat2, double lon2) {
    double dLon = radians(lon2 - lon1);
    double y = sin(dLon) * cos(radians(lat2));
    double x = cos(radians(lat1)) * sin(radians(lat2)) - sin(radians(lat1)) * cos(radians(lat2)) * cos(dLon);
    return normalize360(degrees(atan2(y, x)));
}

void forwardMotor() {
    digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
}
void stopMotors() {
    digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
    ledcWrite(CHANNEL_A, 0); ledcWrite(CHANNEL_B, 0);
}

void driveHeading(float err) {
    smoothErr = ALPHA_ERR * err + (1 - ALPHA_ERR) * smoothErr;
    smoothErr = normalize180(smoothErr);
    int BASE = basePwmCur;
    if (fabs(smoothErr) >= ROTATE_THRESH) {
        ledcWrite(CHANNEL_A, MIN_PWM); ledcWrite(CHANNEL_B, MIN_PWM);
        if (smoothErr > 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW); digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH); }
        else { digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH); digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW); }
        return;
    }
    if (fabs(smoothErr) < ANGLE_DEAD_BAND) {
        ledcWrite(CHANNEL_A, BASE); ledcWrite(CHANNEL_B, BASE); forwardMotor(); return;
    }
    int diff = map(abs(smoothErr), ANGLE_DEAD_BAND, ROTATE_THRESH, MIN_DIFF_PWM, MAX_DIFF_PWM);
    int pwmL = BASE, pwmR = BASE;
    if (smoothErr > 0) { pwmL = constrain(BASE + diff, MIN_PWM, 255); pwmR = constrain(BASE - diff, MIN_PWM, 255); }
    else { pwmL = constrain(BASE - diff, MIN_PWM, 255); pwmR = constrain(BASE + diff, MIN_PWM, 255); }
    ledcWrite(CHANNEL_A, pwmL); ledcWrite(CHANNEL_B, pwmR); forwardMotor();
}

String htmlTemplate = R"rawliteral(
<!DOCTYPE html><html lang="vi"><head>
<meta charset="UTF-8"><meta name="viewport" content="width=device-width,initial-scale=1.0">
<title>Điều Khiển Xe</title>
<link rel="stylesheet" href="https://cdn.jsdelivr.net/npm/leaflet@1.9.4/dist/leaflet.css"/>
<style>
body{margin:0;padding:0;display:flex;flex-direction:column;align-items:center;font-family:Arial}
h1{margin:10px 0;font-size:20px}
#map{width:90%;max-width:900px;height:400px;border:2px solid #777;border-radius:6px}
.controls{margin:10px;display:flex;flex-wrap:wrap;gap:8px;justify-content:center}
.controls input{width:120px;padding:6px;border:1px solid #ccc;border-radius:4px}
.controls button{padding:6px 14px;border:none;border-radius:4px;color:#fff;cursor:pointer}
.send-btn{background:#007bff}.test-btn{background:#28a745}.locate-btn{background:#ff6600}.start-btn{background:#28a}.stop-btn{background:#a22}
#info{width:90%;max-width:900px;margin:10px;font-size:14px}#info p{margin:4px 0}
</style></head><body>
<h1>Chọn hoặc Nhập Tọa Độ</h1>
<div id="map"></div>
<div class="controls">
  <input id="latInput" type="number" step="any" placeholder="%LAT%">
  <input id="lngInput" type="number" step="any" placeholder="%LON%">
  <button id="sendBtn"  class="send-btn">Gửi</button>
  <button id="testBtn"  class="test-btn">Kiểm thử</button>
  <button id="locateBtn" class="locate-btn">Xe tôi</button>
  <button id="startBtn" class="start-btn">Bắt đầu</button>
  <button id="stopBtn"  class="stop-btn">Dừng</button>
</div>
<div id="info">
  <p>Tổng quãng đường: <span id="totalDist">-</span> m</p>
  <p>Còn lại: <span id="remainDist">-</span> m</p>
  <p>Hướng cần: <span id="angT">-</span>°</p>
  <p>Hướng hiện tại: <span id="yaw">-</span>°</p>
</div>
<script src="https://cdn.jsdelivr.net/npm/leaflet@1.9.4/dist/leaflet.js"></script>
<script>
const UPDATE_MS=1000;
let tgtLat=%LAT%,tgtLon=%LON%,totalDist=0;
const map=L.map('map').setView([tgtLat,tgtLon],17);
L.tileLayer('https://{s}.google.com/vt/lyrs=y&x={x}&y={y}&z={z}',{maxZoom:20,subdomains:['mt0','mt1','mt2','mt3']}).addTo(map);
const marker=L.marker([tgtLat,tgtLon]).addTo(map),robot=L.marker([tgtLat,tgtLon]).addTo(map);
const latInput=document.getElementById('latInput'),lngInput=document.getElementById('lngInput');
document.getElementById('sendBtn').onclick=()=>{const a=parseFloat(latInput.value),b=parseFloat(lngInput.value);
 if(!isNaN(a)&&!isNaN(b)){tgtLat=a;tgtLon=b;marker.setLatLng([a,b]);
  totalDist=haversine(robot.getLatLng().lat,robot.getLatLng().lng,a,b);
  document.getElementById('totalDist').innerText=totalDist.toFixed(2);
  fetch(`/set?lat=${a}&lng=${b}`);}};
document.getElementById('testBtn').onclick=()=>{const a=parseFloat(latInput.value),b=parseFloat(lngInput.value);
 if(!isNaN(a)&&!isNaN(b)){map.setView([a,b],17);marker.setLatLng([a,b]);}};
document.getElementById('locateBtn').onclick=()=>{const p=robot.getLatLng();map.setView([p.lat,p.lng],map.getZoom());};
document.getElementById('startBtn').onclick=()=>fetch('/start');
document.getElementById('stopBtn').onclick =()=>fetch('/stop');
map.on('click',e=>{tgtLat=e.latlng.lat;tgtLon=e.latlng.lng;marker.setLatLng([tgtLat,tgtLon]);
 latInput.value=tgtLat.toFixed(6);lngInput.value=tgtLon.toFixed(6);
 totalDist=haversine(robot.getLatLng().lat,robot.getLatLng().lng,tgtLat,tgtLon);
 document.getElementById('totalDist').innerText=totalDist.toFixed(2);
 fetch(`/set?lat=${tgtLat}&lng=${tgtLon}`);});
setInterval(()=>{fetch('/loc').then(r=>r.json()).then(j=>{
 if(j.lat!==undefined){
  robot.setLatLng([j.lat,j.lng]);map.panTo([j.lat,j.lng]);
  const remain=haversine(j.lat,j.lng,tgtLat,tgtLon);
  document.getElementById('remainDist').innerText=remain.toFixed(2);
  if(totalDist===0){totalDist=remain;document.getElementById('totalDist').innerText=remain.toFixed(2);}
  document.getElementById('angT').innerText=j.brg.toFixed(1);
  document.getElementById('yaw').innerText=j.yaw.toFixed(1);
 }});},UPDATE_MS);
function haversine(lat1,lon1,lat2,lon2){
 const R=6371000;const toRad=x=>x*Math.PI/180;const dLat=toRad(lat2-lat1),dLon=toRad(lon2-lon1);
 const a=Math.sin(dLat/2)**2+Math.cos(toRad(lat1))*Math.cos(toRad(lat2))*Math.sin(dLon/2)**2;
 return 2*R*Math.atan2(Math.sqrt(a),Math.sqrt(1-a));}
</script></body></html>
)rawliteral";

void handleRoot() {
    String s = htmlTemplate;
    s.replace("%LAT%", String(TARGET_LAT, 6));
    s.replace("%LON%", String(TARGET_LON, 6));
    server.send(200, "text/html", s);
}
void handleSet() {
    if (server.hasArg("lat") && server.hasArg("lng")) {
        TARGET_LAT = server.arg("lat").toDouble();
        TARGET_LON = server.arg("lng").toDouble();
    }
    server.send(200, "text/plain", "OK");
}
void handleStart() {
    started = true;
    server.send(200, "text/plain", "OK");
}
void handleStop() {
    started = false;
    stopMotors();
    server.send(200, "text/plain", "OK");
}
void handleLoc() {
    unsigned long now = millis();
    if (now - lastLocSentMs < 200) { server.send(200, "application/json", "{}"); return; }
    lastLocSentMs = now;
    String j = String("{\"lat\":") + String(filtLat, 6) + ",\"lng\":" + String(filtLon, 6)
        + ",\"brg\":" + String(navBearing, 1) + ",\"yaw\":" + String(currentYaw, 1) + "}";
    server.send(200, "application/json", j);
}

void ekf_predict(float dt, float ax, float ay) {
    xEst[0] += xEst[2] * dt + 0.5 * ax * dt * dt;
    xEst[1] += xEst[3] * dt + 0.5 * ay * dt * dt;
    xEst[2] += ax * dt;
    xEst[3] += ay * dt;
    for (int i = 0; i < 4; i++) P[i][i] += Q[i];
}
void ekf_update(float e_meas, float n_meas) {
    float z[2] = { e_meas, n_meas };
    float y[2] = { z[0] - xEst[0], z[1] - xEst[1] };
    for (int i = 0; i < 2; i++) {
        float S = P[i][i] + Rgps * Rgps;
        float K = P[i][i] / S;
        xEst[i] += K * y[i];
        P[i][i] -= K * P[i][i];
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(PIN_BTN_START, INPUT_PULLUP);
    pinMode(PIN_BTN_STOP, INPUT_PULLUP);
    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);
    ledcSetup(CHANNEL_A, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(ENA, CHANNEL_A);
    ledcSetup(CHANNEL_B, PWM_FREQ, PWM_RESOLUTION);
    ledcAttachPin(ENB, CHANNEL_B);
    stopMotors();

    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) { delay(100); }
    Serial.print("IP: ");
    Serial.println(WiFi.localIP());

    server.on("/", handleRoot);
    server.on("/set", handleSet);
    server.on("/loc", handleLoc);
    server.on("/start", handleStart);
    server.on("/stop", handleStop);
    server.begin();

    gpsSerial.begin(115200, SERIAL_8N1, 16, 17);
    gpsSerial.println("$PMTK220,200*2C");
    gpsSerial.println("$PMTK300,200,0,0,0,0*2F");

    Wire.begin();
    compass.begin();
    compass.setRange(HMC5883L_RANGE_1_3GA);
    compass.setMeasurementMode(HMC5883L_CONTINOUS);
    compass.setDataRate(HMC5883L_DATARATE_15HZ);
    compass.setSamples(HMC5883L_SAMPLES_8);

    imu.setWire(&Wire);
    imu.beginAccel();
    imu.beginGyro();

    lastCtrlMs = millis();
    Serial.println("System ready");
}

void loop() {
    server.handleClient();
    while (gpsSerial.available()) gps.encode(gpsSerial.read());

    bool gpsOK = gps.location.isUpdated() && gps.location.isValid() && gps.hdop.isValid() && gps.hdop.value() <= MAX_HDOP;
    if (gpsOK) {
        latBuf[bufIdx] = gps.location.lat();
        lonBuf[bufIdx] = gps.location.lng();
        bufIdx = (bufIdx + 1) % GPS_BUF;
        if (bufCnt < GPS_BUF) bufCnt++;
        double lat = median7(latBuf, bufCnt), lon = median7(lonBuf, bufCnt);
        if (lat0 == 0) {
            lat0 = lat;
            lon0 = lon;
            kalX.updateEstimate(0);
            kalY.updateEstimate(0);
            xEst[0] = 0; xEst[1] = 0; xEst[2] = 0; xEst[3] = 0;
        }
        double dx = degLon2m(lon - lon0, lat);
        double dy = (lat - lat0) * DEG_TO_M_LAT;
        if (fabs(dx - lastEstX) <= 1.5 && fabs(dy - lastEstY) <= 1.5) {
            float mErr = max(0.3f, gps.hdop.value() / 100.0f);
            kalX.setMeasurementError(mErr * mErr);
            kalY.setMeasurementError(mErr * mErr);
            lastEstX = kalX.updateEstimate(dx);
            lastEstY = kalY.updateEstimate(dy);
            filtLon = lon0 + m2degLon(lastEstX, lat0);
            filtLat = lat0 + lastEstY / DEG_TO_M_LAT;
            navDistance = haversine(filtLat, filtLon, TARGET_LAT, TARGET_LON);
            navBearing = bearing(filtLat, filtLon, TARGET_LAT, TARGET_LON);
        }
    }

    imu.accelUpdate();
    imu.gyroUpdate();
    accelX = imu.accelX();
    accelY = imu.accelY();
    gyroZ = imu.gyroZ();
    
    Vector v = compass.readNormalize();
    mxBuf[mIdx] = v.XAxis;
    myBuf[mIdx] = v.YAxis;
    mIdx = (mIdx + 1) % MA_N;
    float sx = 0, sy = 0;
    for (int i = 0; i < MA_N; i++) {
        sx += mxBuf[i];
        sy += myBuf[i];
    }
    currentYaw=normalize360(degrees(atan2(sy/MA_N,sx/MA_N)));
    // === Complementary Filter ===
    unsigned long nowYaw = millis();
    float dtYaw = (nowYaw - lastYawUpdate) / 1000.0f;
    lastYawUpdate = nowYaw;

    // GyroZ thường tính theo deg/s → cần tích phân theo thời gian
    float gyroDelta = gyroZ * dtYaw;
    compYaw = alphaComp * (compYaw + gyroDelta) + (1 - alphaComp) * currentYaw;
    compYaw = normalize360(compYaw);  // đảm bảo không vượt quá 360°
 

    static unsigned long lastEKF = 0;
    float dtEKF = 0.1f;
    if (millis() - lastEKF >= (unsigned long)(dtEKF * 1000)) {
        float dt = (millis() - lastEKF) / 1000.0f;
        lastEKF = millis();
        float theta = magYawDeg * DEG_TO_RAD;
        float ax_enu = accelX * cos(theta) - accelY * sin(theta);
        float ay_enu = accelX * sin(theta) + accelY * cos(theta);
        ekf_predict(dt, ax_enu, ay_enu);
        if (gpsOK) {
            double dx = degLon2m(gps.location.lng() - lon0, gps.location.lat());
            double dy = (gps.location.lat() - lat0) * DEG_TO_M_LAT;
            ekf_update(dx, dy);
        }
    }

    unsigned long now = millis();
    if (now - lastCtrlMs >= CTRL_PERIOD_MS) {
        lastCtrlMs = now;
        if (navDistance <= STOP_DIST_M) { stopMotors(); started = false; }
        else if (navDistance <= SLOW_DIST_M) { basePwmCur = BASE_PWM_NEAR; }
        else { basePwmCur = BASE_PWM; }
        if (started) {
            float err = angleDiff(navBearing, compYaw);
            if (navDistance > STOP_DIST_M || fabs(err) > ANGLE_DEAD_BAND) driveHeading(err);
            else stopMotors();
        }
    }

    Serial.print("RAW_YAW:"); Serial.print(rawYaw, 2);
    Serial.print(",FILTERED_YAW:"); Serial.print(magYawDeg, 2);
    Serial.print(",GPS_RAW_LAT:"); Serial.print(gps.location.lat(), 6);
    Serial.print(",GPS_RAW_LON:"); Serial.print(gps.location.lng(), 6);
    Serial.print(",GPS_FIL_LAT:"); Serial.print(filtLat, 6);
    Serial.print(",GPS_FIL_LON:"); Serial.print(filtLon, 6);
    Serial.println();
}
