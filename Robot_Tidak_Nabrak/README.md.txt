# Robot Line Follower PID menggunakan Webots

## Deskripsi
Project ini merupakan implementasi robot Line Follower menggunakan simulator Webots dengan metode kontrol PID (Proportional, Integral, Derivative).

Robot dirancang untuk mengikuti jalur garis hitam pada permukaan putih dengan memanfaatkan sensor dan pengaturan kecepatan motor.

## Teknologi yang Digunakan
- Webots
- Bahasa pemrograman C
- PID Controller

## Fitur
- Mendeteksi garis hitam menggunakan sensor.
- Mengikuti jalur secara otomatis.
- Menggunakan metode PID untuk mengontrol pergerakan robot.
- Mengatur kecepatan motor berdasarkan posisi garis.
- Menangani tikungan dan perubahan jalur.

## Struktur Folder
- `controllers/` : Berisi program pengendali robot.
- `worlds/` : Berisi file simulasi Webots.
- `protos/` : Berisi model komponen tambahan jika digunakan.

## Cara Menjalankan
1. Buka aplikasi Webots.
2. Pilih menu File → Open World.
3. Buka file simulasi `.wbt` di folder `worlds`.
4. Tekan tombol Play untuk menjalankan simulasi.

## Author
Nama: Isi nama kamu