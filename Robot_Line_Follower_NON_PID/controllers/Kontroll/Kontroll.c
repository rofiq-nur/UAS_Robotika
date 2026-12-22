// ============================================================
// Nama Pembuat    : Ainur Rofiq
// NIM             : 24080960033
// Kelas           : TIF 5D
// Dosen Pengampu  : Solichudin, M.T.
//
// Nama Program    : Robot Line Follower (Line Follower Non-PID)
// Project         : Project 2
// Platform        : Webots R2025a
// Bahasa          : C
// Robot           : E-puck (2 Motor, 3 Sensor Garis)
//
// Nama Motor      : 1. left wheel motor
//                   2. right wheel motor
//
// Nama Sensor     : 1. Sensor_Kiri
//                   2. Sensor_Tengah
//                   3. Sensor_Kanan
//
// Metode          : Line Follower Non-PID menggunakan pembacaan
//                   Distance Sensor dan logika percabangan
//                   (if-else) untuk menentukan pergerakan robot.
// ============================================================
#include <stdio.h>              // Library untuk menampilkan data sensor dan motor pada console.
#include <math.h>               // Library matematika, disertakan untuk mendukung fungsi matematika.

#include <webots/robot.h>       // Library untuk menginisialisasi dan mengendalikan robot Webots.
#include <webots/motor.h>       // Library untuk mengatur kecepatan dan posisi motor.
#include <webots/distance_sensor.h> // Library untuk membaca nilai sensor jarak.

// Menentukan interval pembaruan sensor dan motor sebesar 64 milidetik.
#define TIME_STEP 64

// Menentukan batas kecepatan maksimum motor sebesar 6.28.
#define MAX_SPEED 6.28

// Menentukan batas nilai sensor untuk membedakan garis hitam dan permukaan putih.
// Nilai sensor lebih dari 8.0 dianggap mendeteksi garis hitam.
#define THRESHOLD 8.0

// Menentukan kecepatan kedua roda ketika robot berjalan lurus.
#define BASE_SPEED 0.85

// Menentukan kecepatan roda bagian dalam dan luar ketika robot melakukan koreksi sedang.
#define MEDIUM_INNER 0.45
#define MEDIUM_OUTER 0.90

// Menentukan kecepatan roda bagian dalam dan luar ketika robot melakukan koreksi kuat.
#define STRONG_INNER 0.20
#define STRONG_OUTER 0.90

// Menentukan kecepatan roda ketika robot kehilangan garis dan sedang mencari garis kembali.
#define SEARCH_INNER 0.15
#define SEARCH_OUTER 0.45

// Menentukan konfigurasi pembagian kecepatan motor untuk arah belokan.
// Nilai 1 menggunakan konfigurasi motor terbalik, sedangkan nilai 0 menggunakan konfigurasi normal.
#define REVERSE_STEERING 1

// Mendeklarasikan variabel untuk menyimpan perangkat motor kiri.
WbDeviceTag motor_kiri;

// Mendeklarasikan variabel untuk menyimpan perangkat motor kanan.
WbDeviceTag motor_kanan;

// Mendeklarasikan variabel untuk menyimpan perangkat sensor kiri.
WbDeviceTag sensor_kiri;

// Mendeklarasikan variabel untuk menyimpan perangkat sensor tengah.
WbDeviceTag sensor_tengah;

// Mendeklarasikan variabel untuk menyimpan perangkat sensor kanan.
WbDeviceTag sensor_kanan;

// Menyimpan arah terakhir ketika garis hitam berhasil terdeteksi.
// Nilai -1 menunjukkan arah kiri, sedangkan nilai 1 menunjukkan arah kanan.
int last_direction = -1;

// Membuat fungsi untuk membatasi kecepatan motor agar tidak melebihi batas maksimum.
double limit_speed(double speed) {

  // Jika kecepatan lebih besar dari MAX_SPEED, nilainya diubah menjadi MAX_SPEED.
  if (speed > MAX_SPEED)
    speed = MAX_SPEED;

  // Jika kecepatan lebih kecil dari -MAX_SPEED, nilainya diubah menjadi -MAX_SPEED.
  if (speed < -MAX_SPEED)
    speed = -MAX_SPEED;

  // Mengembalikan nilai kecepatan yang sudah dibatasi.
  return speed;
}

// Membuat fungsi untuk mengirimkan perintah kecepatan kepada motor kiri dan kanan.
void set_motor_speed(double kiri, double kanan) {

  // Membatasi kecepatan motor kiri agar tidak melebihi batas yang ditentukan.
  kiri = limit_speed(kiri);

  // Membatasi kecepatan motor kanan agar tidak melebihi batas yang ditentukan.
  kanan = limit_speed(kanan);

  // Mengirimkan nilai kecepatan kepada motor kiri.
  wb_motor_set_velocity(motor_kiri, kiri);

  // Mengirimkan nilai kecepatan kepada motor kanan.
  wb_motor_set_velocity(motor_kanan, kanan);
}

// Membuat fungsi untuk mengatur pergerakan robot ketika harus berbelok ke kiri.
// Parameter kiri dan kanan digunakan untuk menyimpan kecepatan masing-masing motor.
// Parameter kuat menentukan tingkat koreksi, yaitu 0 untuk sedang dan 1 untuk kuat.
void belok_kiri(double *kiri, double *kanan, int kuat) {

#if REVERSE_STEERING

  // Memeriksa apakah robot membutuhkan koreksi kuat ke kiri.
  if (kuat) {

    // Memberikan kecepatan lebih tinggi kepada roda kiri sebagai roda bagian luar.
    *kiri = STRONG_OUTER;

    // Memberikan kecepatan lebih rendah kepada roda kanan sebagai roda bagian dalam.
    *kanan = STRONG_INNER;

  } else {

    // Memberikan kecepatan roda kiri untuk koreksi sedang.
    *kiri = MEDIUM_OUTER;

    // Memberikan kecepatan roda kanan untuk koreksi sedang.
    *kanan = MEDIUM_INNER;
  }

#else

  // Memeriksa apakah robot membutuhkan koreksi kuat dengan konfigurasi motor normal.
  if (kuat) {

    // Mengatur kecepatan motor kiri untuk koreksi kuat.
    *kiri = STRONG_INNER;

    // Mengatur kecepatan motor kanan untuk koreksi kuat.
    *kanan = STRONG_OUTER;

  } else {

    // Mengatur kecepatan motor kiri untuk koreksi sedang.
    *kiri = MEDIUM_INNER;

    // Mengatur kecepatan motor kanan untuk koreksi sedang.
    *kanan = MEDIUM_OUTER;
  }

#endif
}

// Membuat fungsi untuk mengatur pergerakan robot ketika harus berbelok ke kanan.
// Pembagian kecepatan motor merupakan kebalikan dari fungsi belok_kiri().
void belok_kanan(double *kiri, double *kanan, int kuat) {

#if REVERSE_STEERING

  // Memeriksa apakah robot membutuhkan koreksi kuat ke kanan.
  if (kuat) {

    // Memberikan kecepatan lebih rendah kepada roda kiri sebagai roda bagian dalam.
    *kiri = STRONG_INNER;

    // Memberikan kecepatan lebih tinggi kepada roda kanan sebagai roda bagian luar.
    *kanan = STRONG_OUTER;

  } else {

    // Memberikan kecepatan roda kiri untuk koreksi sedang.
    *kiri = MEDIUM_INNER;

    // Memberikan kecepatan roda kanan untuk koreksi sedang.
    *kanan = MEDIUM_OUTER;
  }

#else

  // Memeriksa apakah robot membutuhkan koreksi kuat dengan konfigurasi motor normal.
  if (kuat) {

    // Mengatur kecepatan motor kiri untuk koreksi kuat.
    *kiri = STRONG_OUTER;

    // Mengatur kecepatan motor kanan untuk koreksi kuat.
    *kanan = STRONG_INNER;

  } else {

    // Mengatur kecepatan motor kiri untuk koreksi sedang.
    *kiri = MEDIUM_OUTER;

    // Mengatur kecepatan motor kanan untuk koreksi sedang.
    *kanan = MEDIUM_INNER;
  }

#endif
}

// Fungsi main merupakan bagian utama yang pertama kali dijalankan ketika program dimulai.
int main() {

  // Menginisialisasi robot agar program dapat berkomunikasi dengan perangkat Webots.
  wb_robot_init();

  // Mengambil perangkat motor kiri berdasarkan nama yang terdapat pada model robot.
  motor_kiri = wb_robot_get_device("left wheel motor");

  // Mengambil perangkat motor kanan berdasarkan nama yang terdapat pada model robot.
  motor_kanan = wb_robot_get_device("right wheel motor");

  // Memeriksa apakah perangkat motor kiri atau kanan tidak berhasil ditemukan.
  if (motor_kiri == 0 || motor_kanan == 0) {

    // Menampilkan pesan kesalahan jika salah satu motor tidak ditemukan.
    printf("ERROR: Motor tidak ditemukan!\n");

    // Membersihkan perangkat Webots sebelum program dihentikan.
    wb_robot_cleanup();

    // Menghentikan program dan mengembalikan kode kesalahan.
    return 1;
  }

  // Mengatur motor kiri ke mode kecepatan agar dapat berputar secara terus-menerus.
  wb_motor_set_position(motor_kiri, INFINITY);

  // Mengatur motor kanan ke mode kecepatan agar dapat berputar secara terus-menerus.
  wb_motor_set_position(motor_kanan, INFINITY);

  // Mengambil perangkat sensor kiri berdasarkan nama Sensor_Kiri.
  sensor_kiri = wb_robot_get_device("Sensor_Kiri");

  // Mengambil perangkat sensor tengah berdasarkan nama Sensor_Tengah.
  sensor_tengah = wb_robot_get_device("Sensor_Tengah");

  // Mengambil perangkat sensor kanan berdasarkan nama Sensor_Kanan.
  sensor_kanan = wb_robot_get_device("Sensor_Kanan");

  // Memeriksa apakah salah satu dari ketiga sensor tidak berhasil ditemukan.
  if (sensor_kiri == 0 ||
      sensor_tengah == 0 ||
      sensor_kanan == 0) {

    // Menampilkan pesan kesalahan jika sensor tidak ditemukan.
    printf("ERROR: Sensor tidak ditemukan!\n");

    // Membersihkan perangkat Webots sebelum program dihentikan.
    wb_robot_cleanup();

    // Menghentikan program dan mengembalikan kode kesalahan.
    return 1;
  }

  // Mengaktifkan sensor kiri dengan interval pembacaan sesuai TIME_STEP.
  wb_distance_sensor_enable(sensor_kiri, TIME_STEP);

  // Mengaktifkan sensor tengah dengan interval pembacaan sesuai TIME_STEP.
  wb_distance_sensor_enable(sensor_tengah, TIME_STEP);

  // Mengaktifkan sensor kanan dengan interval pembacaan sesuai TIME_STEP.
  wb_distance_sensor_enable(sensor_kanan, TIME_STEP);

  // Menjalankan perulangan selama simulasi Webots masih aktif.
  while (wb_robot_step(TIME_STEP) != -1) {

    // Membaca nilai sensor kiri dari permukaan lintasan.
    double nilai_kiri = wb_distance_sensor_get_value(sensor_kiri);

    // Membaca nilai sensor tengah dari permukaan lintasan.
    double nilai_tengah = wb_distance_sensor_get_value(sensor_tengah);

    // Membaca nilai sensor kanan dari permukaan lintasan.
    double nilai_kanan = wb_distance_sensor_get_value(sensor_kanan);

    // Mengubah pembacaan sensor kiri menjadi kondisi biner, yaitu 1 jika mendeteksi hitam.
    int kiri = nilai_kiri > THRESHOLD;

    // Mengubah pembacaan sensor tengah menjadi kondisi biner, yaitu 1 jika mendeteksi hitam.
    int tengah = nilai_tengah > THRESHOLD;

    // Mengubah pembacaan sensor kanan menjadi kondisi biner, yaitu 1 jika mendeteksi hitam.
    int kanan = nilai_kanan > THRESHOLD;

    // Menyiapkan variabel untuk menyimpan kecepatan motor kiri.
    double motorL = 0.0;

    // Menyiapkan variabel untuk menyimpan kecepatan motor kanan.
    double motorR = 0.0;

    // Memeriksa apakah ketiga sensor secara bersamaan mendeteksi garis hitam.
    if (kiri && tengah && kanan) {

      // Mengatur motor kiri dengan kecepatan 0.65 agar robot berjalan lebih perlahan.
      motorL = 0.65;

      // Mengatur motor kanan dengan kecepatan 0.65 agar robot berjalan lurus.
      motorR = 0.65;
    }

    // Memeriksa apakah sensor kiri dan tengah mendeteksi garis, sedangkan sensor kanan tidak.
    else if (kiri && tengah && !kanan) {

      // Memanggil fungsi koreksi sedang ke kiri untuk mengubah arah robot.
      belok_kiri(&motorL, &motorR, 0);

      // Menyimpan informasi bahwa garis terakhir terdeteksi di sebelah kiri.
      last_direction = -1;
    }

    // Memeriksa apakah sensor tengah dan kanan mendeteksi garis, sedangkan sensor kiri tidak.
    else if (!kiri && tengah && kanan) {

      // Memanggil fungsi koreksi sedang ke kanan untuk mengubah arah robot.
      belok_kanan(&motorL, &motorR, 0);

      // Menyimpan informasi bahwa garis terakhir terdeteksi di sebelah kanan.
      last_direction = 1;
    }

    // Memeriksa apakah hanya sensor tengah yang mendeteksi garis hitam.
    else if (!kiri && tengah && !kanan) {

      // Memberikan kecepatan dasar kepada motor kiri.
      motorL = BASE_SPEED;

      // Memberikan kecepatan dasar yang sama kepada motor kanan.
      motorR = BASE_SPEED;
    }

    // Memeriksa apakah hanya sensor kiri yang mendeteksi garis hitam.
    else if (kiri && !tengah && !kanan) {

      // Memanggil fungsi koreksi kuat ke kiri.
      belok_kiri(&motorL, &motorR, 1);

      // Menyimpan arah terakhir garis terdeteksi, yaitu kiri.
      last_direction = -1;
    }

    // Memeriksa apakah hanya sensor kanan yang mendeteksi garis hitam.
    else if (!kiri && !tengah && kanan) {

      // Memanggil fungsi koreksi kuat ke kanan.
      belok_kanan(&motorL, &motorR, 1);

      // Menyimpan arah terakhir garis terdeteksi, yaitu kanan.
      last_direction = 1;
    }

    // Memeriksa apakah sensor kiri dan kanan aktif, tetapi sensor tengah tidak aktif.
    else if (kiri && !tengah && kanan) {

      // Memberikan kecepatan 0.55 kepada motor kiri.
      motorL = 0.55;

      // Memberikan kecepatan 0.55 kepada motor kanan agar robot berjalan lurus perlahan.
      motorR = 0.55;
    }

    // Menjalankan kondisi ini jika tidak ada kombinasi sensor sebelumnya yang terpenuhi.
    else {

      // Memeriksa apakah arah terakhir garis terdeteksi adalah sebelah kiri.
      if (last_direction == -1) {

        // Mengarahkan robot untuk mencari garis ke kiri dengan koreksi sedang.
        belok_kiri(&motorL, &motorR, 0);

      } else {

        // Mengarahkan robot untuk mencari garis ke kanan dengan koreksi sedang.
        belok_kanan(&motorL, &motorR, 0);
      }

      // Mengurangi kecepatan motor kiri menjadi 50 persen ketika mencari garis.
      motorL *= 0.50;

      // Mengurangi kecepatan motor kanan menjadi 50 persen ketika mencari garis.
      motorR *= 0.50;
    }

    // Mengirimkan kecepatan yang sudah ditentukan kepada motor kiri dan kanan.
    set_motor_speed(motorL, motorR);

    // Menampilkan nilai sensor kiri, tengah, kanan, serta kecepatan kedua motor.
    printf(
      "Sensor Kiri: %.2f | "       // Menampilkan nilai pembacaan sensor kiri.
      "Sensor Tengah: %.2f | "     // Menampilkan nilai pembacaan sensor tengah.
      "Sensor Kanan: %.2f | "      // Menampilkan nilai pembacaan sensor kanan.
      "Motor Kanan: %.2f | "       // Menampilkan kecepatan motor kanan.
      "Motor Kiri: %.2f\n",        // Menampilkan kecepatan motor kiri dan mengakhiri baris.

      nilai_kiri,                  // Mengisi format pertama dengan nilai sensor kiri.
      nilai_tengah,                // Mengisi format kedua dengan nilai sensor tengah.
      nilai_kanan,                 // Mengisi format ketiga dengan nilai sensor kanan.
      motorR,                      // Mengisi format keempat dengan kecepatan motor kanan.
      motorL                       // Mengisi format kelima dengan kecepatan motor kiri.
    );

  }

  // Membersihkan perangkat dan mengakhiri komunikasi dengan Webots.
  wb_robot_cleanup();

  // Mengembalikan nilai 0 sebagai tanda program selesai tanpa kesalahan.
  return 0;
}
