# THMS 24/7 MQTT-to-Firebase Bridge & Secure OTA Server

Yeh Node.js backend 24/7 do kaam karta hai:
1. MQTT broker (`otplai.com`) se telemetry sun kar **Firebase Realtime Database (`/telemetry_history`)** me save karta hai.
2. **Admin-Only Secure OTA Server** chalata hai jahan saari `.bin` firmware files permanently store hoti hain (`ota_data/firmware/`), aur aap **ALL devices** ya **Specific MAC IDs** ko update ya **1-Click Rollback** bhej sakte hain.

---

## `otplai.com` VPS Par Host Karne Ka Tarika (Recommended — Permanent Storage)

1. Server par files upload/pull karein (agar Git repo use kar rahe hain toh `index.html`, `ota-admin.html`, aur `thms-firebase-backend/` saath rahenge).
2. Dependencies install karein:
```bash
cd thms-firebase-backend
npm install
```
3. `.env` file me OTA Admin security variables add karein (purani MQTT/Firebase settings ke neeche):
```env
PORT=3000
OTA_ADMIN_PASS=ApnaStrongPasswordYahanLikhein
OTA_DEVICE_TOKEN=ApnaRandomDeviceTokenYahanLikhein
PUBLIC_OTA_URL=https://ota.otplai.com
ALLOWED_ORIGINS=*
```
   *(Ya agar subpath proxy use karna ho jaise `https://otplai.com/thms-api`, toh `PUBLIC_OTA_URL=https://otplai.com/thms-api` rakhein.)*
4. PM2 se 24/7 background me chalayein:
```bash
npm install -g pm2
pm2 start server.js --name thms-firebase-bridge
pm2 save
pm2 startup
```
5. **Apache HTTPS Reverse Proxy (`otplai.com` par SSL ke liye):**
   Browser dashboard (`https://...`) aur ESP32 OTA dono ke liye HTTPS zaroori hai. Apache vhost me `ProxyPass`:
```apache
<VirtualHost *:443>
    ServerName ota.otplai.com
    # Use existing otplai.com SSLCertificateFile / KeyFile
    ProxyPreserveHost On
    ProxyPass / http://127.0.0.1:3000/
    ProxyPassReverse / http://127.0.0.1:3000/
</VirtualHost>
```
   *(Ya existing `otplai.com` vhost ke andar `/thms-api/` proxy karein: `ProxyPass /thms-api/ http://127.0.0.1:3000/` + `RequestHeader set X-Forwarded-Prefix "/thms-api"`.)*

---

## Local PC Par Test Karna Ho Toh:

```bash
cd D:\THMS\thms-firebase-backend
npm install
# .env me OTA_ADMIN_PASS=... add karein
npm start
```
Phir:
- Status page: `http://localhost:3000/`
- Dashboard khol kar (`D:\THMS\index.html`) search box me **`ota-admin`** (ya **`oxmo-ota`**) likh kar **Enter** dabayein → `ota-admin.html` open hoga aur `OTA_ADMIN_PASS` maangega.

---

## Security & Features Summary
- **Admin Endpoints (`/api/ota/state`, `/upload`, `/activate`, `/target`, `/release`)** bina valid `OTA_ADMIN_PASS` login Bearer token ke `401 Unauthorized` return karte hain.
- **Per-MAC vs ALL Rollout:** Upload karte waqt ya Stored Releases Vault se kisi bhi purani file ko 1 click me **ALL** boards ya **Selected MAC ID(s)** par deploy / rollback kar sakte hain.
- **Duplicate Data Note:** Jab VPS par MQTT-to-Firebase bridge live chalne lage (`/health` par `packets_saved` badhta dikhe), toh `D:\THMS\index.html` se `saveToFirebase(mac, data);` hata sakte hain taaki double save na ho.
