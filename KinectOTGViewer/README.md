# KinectOTGViewer (Android 9.0+ / API 28)

Proyek Android Studio siap kompilasi menjadi APK untuk menampilkan **Dual Depth (11-bit 640×480)** dan **Infrared (8-bit 640×480)** dari sensor **Xbox 360 Kinect (0x045e:0x02ae)** melalui USB OTG tanpa akses root, lengkap dengan **Logo Kinect 360**, **Deteksi Wajah**, dan **Deteksi Tulang Motion Capture**.

## Spesifikasi Konfigurasi
- **Nama Aplikasi**: KinectOTGViewer
- **Package ID**: `com.kinectviewer.otg`
- **Minimum SDK**: API 28 (Android 9.0 Pie)
- **Mode Bawaan**: Dual Depth + Infrared
- **Driver Native**: Kernel Linux `usbfs` (`USBDEVFS_SUBMITURB`) langsung lewat NDK — tidak butuh library `libusb.so` eksternal.
- **Motor Tilt (0x02b0)**: Dinonaktifkan.

## Cara Build Menjadi File .APK Siap Pasang
### Opsi 1: Langsung di Android Studio (Lokal)
1. Ekstrak file ZIP ini.
2. Buka Android Studio → **File → Open** → pilih folder `KinectOTGViewer`.
3. Tunggu Gradle Sync selesai, lalu klik **Build → Build Bundle(s) / APK(s) → Build APK(s)**.
4. File APK siap pasang berada di `app/build/outputs/apk/debug/app-debug.apk`.

### Opsi 2: Build Otomatis di Cloud (Tanpa Instal Android Studio)
1. Unggah isi folder ini ke repositori GitHub baru.
2. Buka tab **Actions** → jalankan workflow **Build KinectOTGViewer APK**.
3. Unduh file `KinectOTGViewer-debug-apk` dari hasil build.
