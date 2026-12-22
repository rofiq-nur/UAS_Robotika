// ============================================================
// IDENTITAS PROGRAM
// ============================================================
// Nama Pembuat    : Ainur Rofiq
// NIM             : 24080960033
// Kelas           : TIF 5D
// Dosen Pengampu  : Solichudin, M.T.
// Nama Program    : Robot Penghindar Rintangan (Obstacle Avoidance)
// Project         : Project 1
// Platform        : Webots R2025a
// Bahasa          : C
// Robot           : E-puck (2 Motor, 3 Sensor Jarak)
// Nama Sensor     : 1. Sensor_Depan_Kiri
//                   2. Sensor_Depan_Tengah
//                   3. Sensor_Depan_Kanan
// Metode          : Obstacle Avoidance menggunakan Distance Sensor
//                   dan Finite State Machine (FSM)
// ============================================================
#include <stdio.h>  // Library untuk menampilkan informasi ke Console Webots.
#include <math.h>   // Library untuk fungsi matematika seperti fmax() dan isfinite().

#include <webots/robot.h>             // Library untuk fungsi dasar robot Webots.
#include <webots/motor.h>             // Library untuk mengendalikan motor robot.
#include <webots/distance_sensor.h>   // Library untuk membaca sensor jarak.

// Menentukan interval waktu simulasi sebesar 32 milidetik.
#define TIME_STEP 32

// Menentukan jumlah sensor jarak yang digunakan robot.
#define SENSOR_COUNT 3

// Menentukan indeks sensor kiri, tengah, dan kanan pada array.
#define LEFT_SENSOR 0
#define CENTER_SENSOR 1
#define RIGHT_SENSOR 2

// Menyimpan nama ketiga sensor sesuai nama perangkat di Webots.
static const char *sensor_names[SENSOR_COUNT] = {
  "Sensor_Depan_Kiri",    // Nama sensor yang berada di depan kiri robot.
  "Sensor_Depan_Tengah",  // Nama sensor yang berada di depan tengah robot.
  "Sensor_Depan_Kanan"    // Nama sensor yang berada di depan kanan robot.
};

// Menentukan batas pembacaan sensor ketika robot mulai memperlambat kecepatan.
#define SLOW_THRESHOLD 300.0

// Menentukan batas pembacaan sensor ketika rintangan dianggap terlalu dekat.
#define STOP_THRESHOLD 600.0

// Menentukan kecepatan robot ketika bergerak maju secara normal.
#define FORWARD_SPEED 3.0

// Menentukan kecepatan robot ketika mulai mendekati rintangan.
#define SLOW_SPEED 1.5

// Menentukan kecepatan robot ketika melakukan gerakan mundur.
#define BACKWARD_SPEED 2.0

// Menentukan kecepatan motor ketika robot melakukan belokan.
#define TURN_SPEED 2.0

// Menentukan jumlah langkah simulasi untuk melakukan gerakan mundur.
#define BACK_STEPS 24

// Menentukan jumlah langkah simulasi untuk melakukan gerakan belok.
#define TURN_STEPS 22

// Menentukan jumlah langkah simulasi untuk bergerak maju setelah belokan.
#define CLEAR_STEPS 25

// Menyimpan identitas perangkat ketiga sensor jarak.
static WbDeviceTag sensors[SENSOR_COUNT];

// Menyimpan identitas perangkat motor kiri dan kanan.
static WbDeviceTag left_motor;
static WbDeviceTag right_motor;

// Membuat tipe data untuk menentukan status pergerakan robot.
typedef enum {
  FORWARD,    // Robot bergerak maju secara normal.
  BACKWARD,   // Robot bergerak mundur untuk menjauhi rintangan.
  TURN,       // Robot melakukan gerakan berbelok.
  MOVE_CLEAR  // Robot bergerak maju setelah melakukan belokan.
} RobotState;

// Menentukan kondisi awal robot, yaitu bergerak maju.
static RobotState state = FORWARD;

// Menyimpan jumlah langkah simulasi pada setiap gerakan.
static int counter = 0;

// Menyimpan arah belokan yang akan dilakukan robot.
// Nilai 1 berarti belok kanan dan -1 berarti belok kiri.
static int turn_direction = 1;

// Menyimpan arah belokan sebelumnya sebagai referensi.
static int last_turn_direction = -1;

// Fungsi untuk mengatur kecepatan motor kiri dan kanan.
static void set_motor_speed(double left, double right) {

  // Mengatur kecepatan motor kiri sesuai nilai parameter left.
  wb_motor_set_velocity(left_motor, left);

  // Mengatur kecepatan motor kanan sesuai nilai parameter right.
  wb_motor_set_velocity(right_motor, right);
}

// Fungsi untuk mengambil nilai pembacaan sensor berdasarkan indeksnya.
static double read_sensor(int index) {

  // Mengambil dan mengembalikan nilai sensor dari Webots.
  return wb_distance_sensor_get_value(sensors[index]);
}

// Fungsi untuk mencari dan mengaktifkan seluruh perangkat robot.
static int init_devices(void) {

  // Mengambil perangkat motor kiri berdasarkan nama perangkat di Webots.
  left_motor = wb_robot_get_device("left wheel motor");

  // Mengambil perangkat motor kanan berdasarkan nama perangkat di Webots.
  right_motor = wb_robot_get_device("right wheel motor");

  // Memeriksa apakah motor kiri atau kanan tidak berhasil ditemukan.
  if (left_motor == 0 || right_motor == 0) {

    // Menampilkan pesan kesalahan jika motor tidak ditemukan.
    printf("ERROR: Motor tidak ditemukan!\n");

    // Mengembalikan nilai 0 karena inisialisasi gagal.
    return 0;
  }

  // Mengatur motor kiri ke mode kecepatan tanpa target posisi tertentu.
  wb_motor_set_position(left_motor, INFINITY);

  // Mengatur motor kanan ke mode kecepatan tanpa target posisi tertentu.
  wb_motor_set_position(right_motor, INFINITY);

  // Menghentikan kedua motor sebelum robot mulai bergerak.
  set_motor_speed(0.0, 0.0);

  // Melakukan perulangan untuk mengambil ketiga perangkat sensor.
  for (int i = 0; i < SENSOR_COUNT; i++) {

    // Mengambil perangkat sensor berdasarkan nama yang tersimpan dalam array.
    sensors[i] = wb_robot_get_device(sensor_names[i]);

    // Memeriksa apakah perangkat sensor berhasil ditemukan.
    if (sensors[i] == 0) {

      // Menampilkan nama sensor yang tidak berhasil ditemukan.
      printf("ERROR: Sensor tidak ditemukan: %s\n", sensor_names[i]);

      // Mengembalikan nilai 0 karena proses inisialisasi gagal.
      return 0;
    }

    // Mengaktifkan sensor agar membaca objek setiap TIME_STEP.
    wb_distance_sensor_enable(sensors[i], TIME_STEP);

    // Menampilkan informasi bahwa sensor berhasil ditemukan.
    printf("Sensor ditemukan: %s\n", sensor_names[i]);
  }

  // Mengembalikan nilai 1 jika seluruh perangkat berhasil diinisialisasi.
  return 1;
}

// Fungsi untuk menentukan arah belokan berdasarkan nilai sensor kiri dan kanan.
static void choose_turn_direction(double left_value, double right_value) {

  // Jika nilai sensor kiri lebih kecil, sisi kiri dianggap lebih bebas.
  if (left_value < right_value) {

    // Menentukan arah belokan ke kiri.
    turn_direction = -1;
  }

  // Jika nilai sensor kanan lebih kecil, sisi kanan dianggap lebih bebas.
  else if (right_value < left_value) {

    // Menentukan arah belokan ke kanan.
    turn_direction = 1;
  }

  // Jika nilai sensor kiri dan kanan sama.
  else {

    // Mengganti arah belokan dari arah sebelumnya.
    turn_direction = -last_turn_direction;
  }

  // Menyimpan arah belokan terbaru sebagai referensi berikutnya.
  last_turn_direction = turn_direction;

  // Memeriksa apakah robot memilih arah belok kanan.
  if (turn_direction == 1) {

    // Menampilkan informasi bahwa robot akan belok kanan.
    printf("HASIL PEMBACAAN: Belok KANAN\n");
  }

  // Jika arah yang dipilih bukan kanan, robot akan belok kiri.
  else {

    // Menampilkan informasi bahwa robot akan belok kiri.
    printf("HASIL PEMBACAAN: Belok KIRI\n");
  }
}

// Fungsi utama yang pertama kali dijalankan ketika program dimulai.
int main(void) {

  // Menginisialisasi sistem robot Webots.
  wb_robot_init();

  // Memanggil fungsi untuk mengaktifkan motor dan sensor.
  if (!init_devices()) {

    // Membersihkan perangkat robot jika proses inisialisasi gagal.
    wb_robot_cleanup();

    // Mengakhiri program dengan status gagal.
    return 1;
  }

  // Menampilkan baris kosong pada Console Webots.
  printf("\n");

  // Menampilkan judul program robot penghindar rintangan.
  printf("====================================\n");
  printf(" ROBOT PENGHINDAR RINTANGAN\n");
  printf(" MENGGUNAKAN 3 SENSOR JARAK\n");
  printf("====================================\n");

  // Menjalankan perulangan selama simulasi Webots masih aktif.
  while (wb_robot_step(TIME_STEP) != -1) {

    // Membaca nilai sensor jarak depan kiri robot.
    double left_value = read_sensor(LEFT_SENSOR);

    // Membaca nilai sensor jarak depan tengah robot.
    double center_value = read_sensor(CENTER_SENSOR);

    // Membaca nilai sensor jarak depan kanan robot.
    double right_value = read_sensor(RIGHT_SENSOR);

    // Memeriksa apakah seluruh nilai sensor merupakan angka yang valid dan tidak negatif.
    if (!isfinite(left_value) ||
        !isfinite(center_value) ||
        !isfinite(right_value) ||
        left_value < 0 ||
        center_value < 0 ||
        right_value < 0) {

      // Menghentikan kedua motor jika pembacaan sensor tidak valid.
      set_motor_speed(0.0, 0.0);

      // Menampilkan peringatan pada Console Webots.
      printf("Sensor tidak valid! Robot berhenti.\n");

      // Melanjutkan ke langkah simulasi berikutnya.
      continue;
    }

    // Memeriksa apakah sensor kiri mendeteksi rintangan terlalu dekat.
    int left_obstacle = left_value >= STOP_THRESHOLD;

    // Memeriksa apakah sensor tengah mendeteksi rintangan terlalu dekat.
    int center_obstacle = center_value >= STOP_THRESHOLD;

    // Memeriksa apakah sensor kanan mendeteksi rintangan terlalu dekat.
    int right_obstacle = right_value >= STOP_THRESHOLD;

    // Menentukan apakah minimal satu sensor mendeteksi rintangan terlalu dekat.
    int obstacle_detected =
      left_obstacle ||
      center_obstacle ||
      right_obstacle;

    // Mengambil nilai sensor terbesar dari ketiga sensor.
    // Nilai ini digunakan untuk menentukan kapan robot mulai memperlambat gerakan.
    double max_value = fmax(
      left_value,
      fmax(center_value, right_value)
    );

    // Membuat penghitung untuk mengatur frekuensi tampilan nilai sensor.
    static int print_counter = 0;

    // Menampilkan nilai sensor setiap 10 langkah simulasi.
    if (print_counter >= 10) {

      // Menampilkan nilai sensor kiri, tengah, dan kanan pada Console Webots.
      printf(
        "Kiri: %.0f | Tengah: %.0f | Kanan: %.0f\n",
        left_value,
        center_value,
        right_value
      );

      // Mengatur ulang penghitung tampilan sensor.
      print_counter = 0;
    }

    // Menambah penghitung setiap satu langkah simulasi.
    print_counter++;

    // Memeriksa status robot untuk menentukan tindakan pergerakan.
    switch (state) {

      case FORWARD:

        // Memeriksa apakah salah satu sensor mendeteksi rintangan terlalu dekat.
        if (obstacle_detected) {

          // Menampilkan informasi bahwa rintangan telah terdeteksi.
          printf("\nRINTANGAN TERDETEKSI!\n");
          printf("Robot mulai mundur.\n");

          // Mengubah status robot menjadi BACKWARD.
          state = BACKWARD;

          // Mengatur ulang penghitung gerakan.
          counter = 0;

          // Memberikan kecepatan negatif pada kedua motor agar robot bergerak mundur.
          set_motor_speed(-BACKWARD_SPEED, -BACKWARD_SPEED);
        }

        // Memeriksa apakah robot mulai mendekati rintangan.
        else if (max_value >= SLOW_THRESHOLD) {

          // Mengurangi kecepatan kedua motor.
          set_motor_speed(SLOW_SPEED, SLOW_SPEED);
        }

        // Jika tidak ada rintangan yang menghalangi pergerakan robot.
        else {

          // Menggerakkan robot maju dengan kecepatan normal.
          set_motor_speed(FORWARD_SPEED, FORWARD_SPEED);
        }

        // Mengakhiri proses pada status FORWARD.
        break;

      case BACKWARD:

        // Menggerakkan kedua motor ke arah mundur.
        set_motor_speed(-BACKWARD_SPEED, -BACKWARD_SPEED);

        // Menambah penghitung setiap langkah robot bergerak mundur.
        counter++;

        // Memeriksa apakah durasi mundur sudah mencapai batas yang ditentukan.
        if (counter >= BACK_STEPS) {

          // Menghentikan kedua motor setelah proses mundur selesai.
          set_motor_speed(0.0, 0.0);

          // Menampilkan informasi bahwa robot telah selesai mundur.
          printf("\nMundur selesai.\n");
          printf("Menganalisis ruang kiri dan kanan...\n");

          // Membandingkan nilai sensor kiri dan kanan untuk menentukan arah belokan.
          choose_turn_direction(left_value, right_value);

          // Mengubah status robot menjadi TURN.
          state = TURN;

          // Mengatur ulang penghitung untuk gerakan belok.
          counter = 0;
        }

        // Mengakhiri proses pada status BACKWARD.
        break;

      case TURN:

        // Memeriksa apakah arah belokan yang dipilih adalah kanan.
        if (turn_direction == 1) {

          // Motor kiri maju dan motor kanan mundur sehingga robot berputar ke kanan.
          set_motor_speed(TURN_SPEED, -TURN_SPEED);
        }

        // Jika arah belokan yang dipilih adalah kiri.
        else {

          // Motor kiri mundur dan motor kanan maju sehingga robot berputar ke kiri.
          set_motor_speed(-TURN_SPEED, TURN_SPEED);
        }

        // Menambah penghitung selama robot melakukan belokan.
        counter++;

        // Memeriksa apakah durasi belokan sudah mencapai batas yang ditentukan.
        if (counter >= TURN_STEPS) {

          // Menampilkan informasi bahwa robot selesai melakukan belokan.
          printf("Belok selesai.\n");
          printf("Robot mulai maju melewati rintangan.\n");

          // Mengubah status robot menjadi MOVE_CLEAR.
          state = MOVE_CLEAR;

          // Mengatur ulang penghitung gerakan.
          counter = 0;
        }

        // Mengakhiri proses pada status TURN.
        break;

      case MOVE_CLEAR:

        // Memeriksa apakah robot kembali mendeteksi rintangan terlalu dekat.
        if (obstacle_detected) {

          // Menampilkan informasi bahwa rintangan kembali terdeteksi.
          printf("Rintangan kembali terdeteksi!\n");
          printf("Robot mundur untuk mencari ruang.\n");

          // Mengubah status robot kembali menjadi BACKWARD.
          state = BACKWARD;

          // Mengatur ulang penghitung gerakan.
          counter = 0;

          // Menggerakkan robot mundur untuk menjauhi rintangan.
          set_motor_speed(-BACKWARD_SPEED, -BACKWARD_SPEED);
        }

        // Jika tidak ada rintangan yang terlalu dekat.
        else {

          // Menggerakkan robot maju untuk melewati rintangan.
          set_motor_speed(FORWARD_SPEED, FORWARD_SPEED);

          // Menambah penghitung durasi gerakan maju.
          counter++;

          // Memeriksa apakah durasi gerakan maju sudah mencapai batas.
          if (counter >= CLEAR_STEPS) {

            // Menampilkan informasi bahwa rintangan berhasil dilewati.
            printf("Rintangan berhasil dilewati.\n");
            printf("Kembali berjalan normal.\n\n");

            // Mengubah status robot kembali menjadi FORWARD.
            state = FORWARD;

            // Mengatur ulang penghitung gerakan.
            counter = 0;
          }
        }

        // Mengakhiri proses pada status MOVE_CLEAR.
        break;
    }
  }

  // Membersihkan dan melepaskan seluruh perangkat robot ketika simulasi dihentikan.
  wb_robot_cleanup();

  // Mengembalikan nilai 0 sebagai tanda program berakhir dengan normal.
  return 0;
}
