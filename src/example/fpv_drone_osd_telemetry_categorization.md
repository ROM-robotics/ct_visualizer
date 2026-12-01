# FPV Drone OSD Telemetry Data Breakdown

စခရင်ရှော့ (Screenshot) များမှ FPV OSD (On-Screen Display) Telemetry Data များ၏ အမျိုးအစားခွဲခြားချက် ဖြစ်ပါသည်။

---

## 1. Speed (အမြန်နှုန်း)
* **Image 1 (How to Build the FASTEST Drone in the World):**
  * `79 km/h` — လက်ရှိ သွားနေသော အမြန်နှုန်း (Speed icon နှင့်အတူ ပြထားပါသည်)
* **Image 2 (High Speed FPV Drone | 375kmh / 233mph):**
  * `210 km/h` — လက်ရှိ သွားနေသော အမြန်နှုန်း (အောက်ခြေ ဘယ်ဘက်)

---

## 2. Location & GPS Coordinates (တည်နေရာ နှင့် လတ္တီကျူ / လောင်ဂျီကျူ)
* **Image 1:**
  * `LON 145.2375991` — Longitude (လောင်ဂျီကျူ တန်ဖိုး)
  * *Note:* ဤ Frame တွင် `LAT` (Latitude) တန်ဖိုး ဖော်ပြထားခြင်း မရှိပါ။
* **Image 2:**
  * `LAT` / `LON` တန်ဖိုးများ Screen ပေါ်တွင် ပါဝင်ခြင်း မရှိပါ။

---

## 3. Altitude, Distance & Navigation (အမြင့်၊ အကွာအဝေး နှင့် လမ်းကြောင်းပြ စနစ်)
* **Image 1:**
  * `ALT 69.1 m` — အမြင့် (Altitude)
  * `25` (Home icon နှင့်အတူ) — Home Distance (သို့မဟုတ်) Heading/Angle အချက်အလက်
  * `199.14` — OSD Header / Sensor Telemetry Data
  * `20700`, `22200`, `21643`, `20900` (ထောင်လိုက်တန်း) — Firmware Layout အလိုက် ပြသထားသော GPS/Telemetry Status သို့မဟုတ် Raw Sensor Counters
* **Image 2:**
  * `QUADMOVR` — Pilot / Craft Name (သို့မဟုတ်) Custom OSD Text Label
  * `6` — Flight Time / Timer (သို့မဟုတ်) Telemetry Value

---

## 4. Power & Battery Status (ဘက်ထရီ နှင့် ပါဝါ အခြေအနေ)
* **Image 2:**
  * `22.26V` — ဘက်ထရီ ဗို့အား (Battery Voltage)
  * `635 mAh` — သုံးစွဲပြီး ပမာဏ (Current Consumption / Capacity in mAh)

---

## 5. Signal & Link Quality (အချက်ပြစနစ် အခြေအနေ)
* **Image 2:**
  * `10` / `329` (ညာဘက်အပေါ်ထောင့်) — Radio Signal Quality (LQ/RSSI/dBm) သို့မဟုတ် Satellite Count / Telemetry Status

---

## အကျဉ်းချုပ် နှိုင်းယှဉ်ချက် (Summary Table)

| Telemetry Type | Image 1 Values | Image 2 Values |
| :--- | :--- | :--- |
| **Speed** | `79 km/h` | `210 km/h` |
| **Longitude (LON)** | `145.2375991` | N/A |
| **Latitude (LAT)** | N/A | N/A |
| **Altitude (ALT)** | `69.1 m` | N/A |
| **Battery Voltage** | N/A | `22.26V` |
| **Battery Capacity** | N/A | `635 mAh` |
| **Craft Name** | N/A | `QUADMOVR` |