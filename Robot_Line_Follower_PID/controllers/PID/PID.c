// Nama : Ainur Rofiq
// NIM : 24080960033
// Kelas : TI-5D
// Projek 3 : Robot Line Follower Kendali PID
/*
============================================================
IDENTITAS PROGRAM

Nama Program    : Robot Line Follower Kendali PID
Project         : Project 3
Platform        : Webots R2025a
Bahasa          : C
Controller      : PID
Robot           : E-puck
Jumlah Sensor   : 4
Jumlah Motor    : 2

Fungsi:
Mengendalikan robot agar dapat mengikuti lintasan garis
menggunakan metode Proportional, Integral, dan Derivative.

============================================================
*/
#include <stdio.h>                         // Library untuk menampilkan informasi ke console.
#include <math.h>                          // Library matematika untuk fungsi fabs() dan INFINITY.

#include <webots/robot.h>                  // Library utama untuk menginisialisasi dan menjalankan robot Webots.
#include <webots/motor.h>                  // Library untuk mengatur kecepatan dan posisi motor.
#include <webots/distance_sensor.h>        // Library untuk membaca nilai sensor garis.

// Menentukan interval pembacaan sensor dan pembaruan motor sebesar 64 milidetik.
#define TIME_STEP 64

// Menentukan batas kecepatan maksimal motor e-puck.
#define MAX_MOTOR_SPEED 6.28

// Menentukan nilai referensi sensor ketika membaca permukaan putih.
#define WHITE_REFERENCE 54.0

// Menentukan nilai referensi sensor ketika membaca garis hitam.
#define BLACK_REFERENCE 163.0

// Menentukan kekuatan minimal pembacaan sensor agar garis dianggap terdeteksi.
#define MIN_LINE_SIGNAL 0.14

// Menghilangkan pembacaan sensor yang terlalu kecil agar noise tidak mengganggu.
#define SENSOR_NOISE_LIMIT 0.08

// Kp mengatur besarnya koreksi berdasarkan penyimpangan garis saat ini.
double Kp = 0.50;

// Ki mengatur koreksi berdasarkan akumulasi error dari waktu ke waktu.
double Ki = 0.0;

// Kd mengatur koreksi berdasarkan perubahan error untuk membantu menstabilkan gerakan.
double Kd = 0.0015;

// Menentukan tingkat penghalusan perubahan nilai derivative.
#define DERIVATIVE_FILTER 0.15

// Membatasi nilai koreksi PID agar tidak terlalu besar.
#define MAX_CORRECTION 1.10

// Menganggap error yang sangat kecil sebagai posisi garis yang mendekati tengah.
#define DEADBAND 0.10

// Menentukan kecepatan maju minimum roda saat melakukan koreksi arah.
#define MIN_FORWARD_SPEED 0.22

// Menentukan batas kecepatan motor paling rendah.
// Nilai negatif memungkinkan motor bergerak mundur.
#define MIN_MOTOR_SPEED -0.40

// Menentukan batas kecepatan keluaran motor yang digunakan program.
#define MAX_MOTOR_OUTPUT 1.60

// Menentukan jumlah langkah robot tetap maju ketika garis sementara tidak terdeteksi.
#define GAP_FORWARD_STEPS 14

// Menentukan jumlah langkah gerakan melengkung saat robot mencari garis.
#define SEARCH_ARC_STEPS 35

// Menentukan kecepatan roda luar ketika robot melakukan pencarian garis.
#define SEARCH_OUTER_SPEED 0.80

// Menentukan kecepatan roda dalam ketika robot melakukan pencarian garis.
#define SEARCH_INNER_SPEED 0.25

// Menentukan kecepatan roda ketika robot melakukan putaran tajam.
#define SEARCH_PIVOT_SPEED 0.70

// Menentukan kecepatan mundur roda bagian dalam saat melakukan putaran tajam.
#define SEARCH_REVERSE_SPEED -0.15

// Mengaktifkan pemeriksaan finish setelah robot melewati 10500 langkah simulasi.
#define FINISH_MIN_STEPS_AFTER_START 10500

// Menentukan kekuatan minimal pembacaan sensor untuk mengenali tanda finish.
#define FINISH_MARKER_THRESHOLD 0.30

// Menentukan jumlah minimal sensor aktif untuk mengenali tanda finish.
#define FINISH_MARKER_MIN_ACTIVE 4

// Menentukan jumlah pembacaan berturut-turut yang diperlukan untuk mengonfirmasi finish.
#define FINISH_CONFIRM_STEPS 2

// Menyimpan identitas perangkat motor kiri yang terhubung ke robot.
WbDeviceTag motor_kiri;

// Menyimpan identitas perangkat motor kanan yang terhubung ke robot.
WbDeviceTag motor_kanan;

// Menyimpan identitas sensor garis paling kiri.
WbDeviceTag sensor_kiri;

// Menyimpan identitas sensor garis kiri tengah.
WbDeviceTag sensor_kiri_tengah;

// Menyimpan identitas sensor garis kanan tengah.
WbDeviceTag sensor_kanan_tengah;

// Menyimpan identitas sensor garis paling kanan.
WbDeviceTag sensor_kanan;

// Menyimpan nilai error posisi garis saat ini.
double error = 0.0;

// Menyimpan nilai error dari pembacaan sebelumnya.
double previous_error = 0.0;

// Menyimpan akumulasi error untuk perhitungan komponen integral.
double integral = 0.0;

// Menyimpan nilai derivative yang telah melalui proses penyaringan.
double derivative_filter = 0.0;

// Menyimpan nilai koreksi PID yang digunakan untuk mengatur motor.
double correction = 0.0;

// Menyimpan kontribusi komponen proportional.
double nilai_P = 0.0;

// Menyimpan kontribusi komponen integral.
double nilai_I = 0.0;

// Menyimpan kontribusi komponen derivative.
double nilai_D = 0.0;

// Menyimpan kecepatan terakhir motor kiri untuk membantu melewati garis putus-putus.
double last_motor_L = 0.90;

// Menyimpan kecepatan terakhir motor kanan untuk membantu melewati garis putus-putus.
double last_motor_R = 0.90;

// Menyimpan arah terakhir garis terdeteksi.
// Nilai -1 menunjukkan garis berada di kiri.
// Nilai 1 menunjukkan garis berada di kanan.
int last_direction = 1;

// Menyimpan arah yang sedang diperiksa oleh program.
int direction_candidate = 1;

// Menghitung berapa kali arah baru terbaca secara konsisten.
int direction_count = 0;

// Menandai apakah garis sebelumnya pernah hilang.
// Nilai 0 berarti garis terdeteksi.
// Nilai 1 berarti garis sedang hilang.
int line_was_lost = 0;

// Menghitung jumlah langkah ketika sensor tidak mendeteksi garis.
int gap_counter = 0;

// Menghitung jumlah langkah yang telah dilakukan saat mencari garis.
int search_counter = 0;

// Menghitung seluruh langkah simulasi sejak robot mulai berjalan.
long total_steps = 0;

// Menghitung berapa kali tanda finish terdeteksi secara berturut-turut.
int finish_counter = 0;

// Menandai apakah robot telah mencapai garis finish.
// Nilai 0 berarti belum selesai.
// Nilai 1 berarti telah selesai.
int finish_reached = 0;

// Membatasi suatu nilai agar tidak lebih kecil dari minimum atau lebih besar dari maksimum.
double batas(double nilai, double minimum, double maksimum)
{
    // Jika nilai lebih kecil dari batas minimum, kembalikan nilai minimum.
    if (nilai < minimum)
        return minimum;

    // Jika nilai lebih besar dari batas maksimum, kembalikan nilai maksimum.
    if (nilai > maksimum)
        return maksimum;

    // Jika nilai masih berada dalam batas, kembalikan nilai aslinya.
    return nilai;
}

// Mengatur kecepatan motor kiri dan kanan sesuai hasil perhitungan program.
void atur_motor(double kecepatan_kiri, double kecepatan_kanan)
{
    // Membatasi kecepatan motor kiri agar sesuai kemampuan motor.
    kecepatan_kiri = batas(
        kecepatan_kiri,                    // Nilai kecepatan motor kiri yang akan diperiksa.
        -MAX_MOTOR_SPEED,                  // Batas kecepatan motor kiri paling rendah.
        MAX_MOTOR_SPEED                    // Batas kecepatan motor kiri paling tinggi.
    );

    // Membatasi kecepatan motor kanan agar sesuai kemampuan motor.
    kecepatan_kanan = batas(
        kecepatan_kanan,                   // Nilai kecepatan motor kanan yang akan diperiksa.
        -MAX_MOTOR_SPEED,                  // Batas kecepatan motor kanan paling rendah.
        MAX_MOTOR_SPEED                    // Batas kecepatan motor kanan paling tinggi.
    );

    // Mengirimkan perintah kecepatan ke motor kiri.
    wb_motor_set_velocity(motor_kiri, kecepatan_kiri);

    // Mengirimkan perintah kecepatan ke motor kanan.
    wb_motor_set_velocity(motor_kanan, kecepatan_kanan);
}

// Membaca sensor dan mengubah nilai mentah menjadi kekuatan garis antara 0 sampai 1.
double baca_kekuatan_garis(WbDeviceTag sensor)
{
    // Mengambil nilai pembacaan asli dari sensor yang ditentukan.
    double nilai = wb_distance_sensor_get_value(sensor);

    // Mengubah nilai sensor mentah menjadi nilai normalisasi berdasarkan referensi putih dan hitam.
    double kekuatan =
        (nilai - WHITE_REFERENCE) /
        (BLACK_REFERENCE - WHITE_REFERENCE);

    // Membatasi hasil normalisasi agar tidak kurang dari 0 dan tidak lebih dari 1.
    kekuatan = batas(kekuatan, 0.0, 1.0);

    // Mengubah pembacaan yang terlalu kecil menjadi nol untuk mengurangi gangguan noise.
    if (kekuatan < SENSOR_NOISE_LIMIT)
        kekuatan = 0.0;

    // Mengembalikan kekuatan garis hasil normalisasi.
    return kekuatan;
}

// Memeriksa apakah keempat sensor mendeteksi tanda hitam yang digunakan sebagai garis finish.
int deteksi_finish(
    double kiri,                           // Nilai normalisasi sensor paling kiri.
    double kiri_tengah,                    // Nilai normalisasi sensor kiri tengah.
    double kanan_tengah,                   // Nilai normalisasi sensor kanan tengah.
    double kanan                           // Nilai normalisasi sensor paling kanan.
)
{
    // Menyiapkan penghitung jumlah sensor yang mendeteksi tanda hitam.
    int jumlah_sensor_aktif = 0;

    // Menambah penghitung jika sensor kiri membaca nilai di atas ambang finish.
    if (kiri >= FINISH_MARKER_THRESHOLD)
        jumlah_sensor_aktif++;

    // Menambah penghitung jika sensor kiri tengah membaca nilai di atas ambang finish.
    if (kiri_tengah >= FINISH_MARKER_THRESHOLD)
        jumlah_sensor_aktif++;

    // Menambah penghitung jika sensor kanan tengah membaca nilai di atas ambang finish.
    if (kanan_tengah >= FINISH_MARKER_THRESHOLD)
        jumlah_sensor_aktif++;

    // Menambah penghitung jika sensor kanan membaca nilai di atas ambang finish.
    if (kanan >= FINISH_MARKER_THRESHOLD)
        jumlah_sensor_aktif++;

    // Memeriksa apakah jumlah sensor aktif sudah memenuhi syarat finish.
    if (jumlah_sensor_aktif >= FINISH_MARKER_MIN_ACTIVE)
    {
        // Mengembalikan nilai 1 sebagai tanda bahwa marker finish terdeteksi.
        return 1;
    }

    // Mengembalikan nilai 0 jika tanda finish belum terdeteksi.
    return 0;
}

// Memperbarui arah terakhir garis berdasarkan nilai error yang terbaca.
void perbarui_arah(double error_sekarang)
{
    // Memeriksa arah jika penyimpangan garis cukup besar.
    if (fabs(error_sekarang) > 0.65)
    {
        // Menyiapkan variabel untuk menyimpan arah baru.
        int arah_baru;

        // Error negatif menunjukkan posisi garis cenderung ke kiri.
        if (error_sekarang < 0)
            arah_baru = -1;

        // Error positif menunjukkan posisi garis cenderung ke kanan.
        else
            arah_baru = 1;

        // Memeriksa apakah arah baru sama dengan arah yang sedang diperiksa.
        if (arah_baru == direction_candidate)
        {
            // Menambah jumlah pembacaan yang konsisten pada arah tersebut.
            direction_count++;
        }
        else
        {
            // Mengganti arah kandidat jika arah pembacaan berubah.
            direction_candidate = arah_baru;

            // Memulai ulang penghitung konsistensi arah.
            direction_count = 1;
        }

        // Memperbarui arah terakhir jika arah baru terbaca konsisten minimal tiga kali.
        if (direction_count >= 3)
        {
            // Menyimpan arah baru sebagai arah terakhir garis.
            last_direction = arah_baru;

            // Mengatur ulang penghitung konsistensi arah.
            direction_count = 0;
        }
    }
}

// Menghitung komponen P, I, dan D secara terpisah untuk menghasilkan koreksi PID.
void kendali_pid()
{
    // Mengubah interval waktu dari milidetik menjadi detik.
    double dt = TIME_STEP / 1000.0;

    // Menganggap error yang berada di bawah deadband sebagai nol.
    if (fabs(error) < DEADBAND)
        error = 0.0;

    // Menghitung komponen proportional berdasarkan error saat ini.
    nilai_P = Kp * error;

    // Menambahkan error saat ini ke akumulasi integral berdasarkan interval waktu.
    integral += error * dt;

    // Membatasi akumulasi integral agar nilainya tidak terlalu besar.
    integral = batas(
        integral,                          // Nilai akumulasi integral yang akan dibatasi.
        -1.0,                              // Batas integral paling rendah.
        1.0                                // Batas integral paling tinggi.
    );

    // Menghitung kontribusi komponen integral berdasarkan nilai Ki.
    nilai_I = Ki * integral;

    // Menghitung perubahan error terhadap waktu untuk mendapatkan derivative.
    double raw_derivative =
        (error - previous_error) / dt;

    // Menghaluskan nilai derivative agar perubahan koreksi tidak terlalu mendadak.
    derivative_filter =
        DERIVATIVE_FILTER * raw_derivative +
        (1.0 - DERIVATIVE_FILTER) * derivative_filter;

    // Menghitung kontribusi komponen derivative berdasarkan nilai Kd.
    nilai_D = Kd * derivative_filter;

    // Menjumlahkan kontribusi proportional, integral, dan derivative.
    double hasil_pid =
        nilai_P +
        nilai_I +
        nilai_D;

    // Membatasi hasil penjumlahan PID agar tidak melewati batas koreksi maksimal.
    hasil_pid = batas(
        hasil_pid,                         // Hasil perhitungan gabungan PID.
        -MAX_CORRECTION,                   // Batas koreksi PID ke arah kiri.
        MAX_CORRECTION                     // Batas koreksi PID ke arah kanan.
    );

    // Menghaluskan perubahan koreksi PID dengan menggabungkan nilai sebelumnya dan nilai baru.
    correction =
        0.75 * correction +
        0.25 * hasil_pid;

    // Menyimpan error saat ini sebagai error sebelumnya untuk perhitungan berikutnya.
    previous_error = error;
}

// Mengatur kecepatan motor berdasarkan besar penyimpangan posisi garis.
void kendali_belokan()
{
    // Mengambil nilai absolut error agar besar penyimpangan tidak bergantung pada arahnya.
    double besar_error = fabs(error);

    // Menyiapkan variabel untuk menyimpan kecepatan dasar kedua motor.
    double kecepatan_dasar;

    // Menggunakan kecepatan tinggi ketika posisi garis mendekati tengah.
    if (besar_error <= 0.5)
    {
        // Menentukan kecepatan dasar saat robot bergerak relatif lurus.
        kecepatan_dasar = 0.90;
    }
    else if (besar_error <= 1.5)
    {
        // Mengurangi kecepatan dasar saat robot melewati belokan ringan atau 45 derajat.
        kecepatan_dasar = 0.75;
    }
    else if (besar_error <= 2.3)
    {
        // Mengurangi kecepatan dasar ketika penyimpangan semakin besar.
        kecepatan_dasar = 0.60;
    }
    else
    {
        // Menggunakan kecepatan lebih rendah untuk menghadapi belokan tajam.
        kecepatan_dasar = 0.45;
    }

    // Menyiapkan variabel batas koreksi berdasarkan kondisi belokan.
    double batas_koreksi;

    // Memeriksa apakah robot masih berada pada kondisi belokan yang tidak terlalu tajam.
    if (besar_error <= 2.3)
    {
        // Memastikan kedua motor tetap mempunyai kecepatan maju minimum.
        batas_koreksi =
            kecepatan_dasar - MIN_FORWARD_SPEED;
    }
    else
    {
        // Memberikan ruang koreksi lebih besar pada belokan tajam.
        batas_koreksi = MAX_CORRECTION;
    }

    // Membatasi koreksi PID berdasarkan kondisi belokan saat ini.
    correction = batas(
        correction,                        // Nilai koreksi PID yang akan dibatasi.
        -batas_koreksi,                    // Batas koreksi ke arah kiri.
        batas_koreksi                      // Batas koreksi ke arah kanan.
    );

    // Menghitung kecepatan motor kiri dengan menambahkan koreksi ke kecepatan dasar.
    double motor_L = kecepatan_dasar + correction;

    // Menghitung kecepatan motor kanan dengan mengurangi koreksi dari kecepatan dasar.
    double motor_R = kecepatan_dasar - correction;

    // Membatasi kecepatan motor kiri agar tetap dalam rentang yang ditentukan.
    motor_L = batas(
        motor_L,                           // Kecepatan motor kiri sebelum pembatasan.
        MIN_MOTOR_SPEED,                   // Batas kecepatan minimum motor kiri.
        MAX_MOTOR_OUTPUT                   // Batas kecepatan maksimum motor kiri.
    );

    // Membatasi kecepatan motor kanan agar tetap dalam rentang yang ditentukan.
    motor_R = batas(
        motor_R,                           // Kecepatan motor kanan sebelum pembatasan.
        MIN_MOTOR_SPEED,                   // Batas kecepatan minimum motor kanan.
        MAX_MOTOR_OUTPUT                   // Batas kecepatan maksimum motor kanan.
    );

    // Menyimpan kecepatan motor kiri terakhir untuk digunakan ketika garis hilang.
    last_motor_L = motor_L;

    // Menyimpan kecepatan motor kanan terakhir untuk digunakan ketika garis hilang.
    last_motor_R = motor_R;

    // Mengirimkan hasil kecepatan motor kiri dan kanan ke perangkat Webots.
    atur_motor(motor_L, motor_R);
}

// Mengatur gerakan robot ketika sensor sementara tidak mendeteksi garis.
void lewati_celah()
{
    // Mengurangi kecepatan motor kiri sebesar 10 persen dari kecepatan terakhir.
    double motor_L = last_motor_L * 0.90;

    // Mengurangi kecepatan motor kanan sebesar 10 persen dari kecepatan terakhir.
    double motor_R = last_motor_R * 0.90;

    // Membatasi kecepatan motor kiri selama melewati bagian garis yang terputus.
    motor_L = batas(
        motor_L,                           // Kecepatan motor kiri yang akan digunakan.
        MIN_MOTOR_SPEED,                   // Batas kecepatan minimum motor kiri.
        1.20                               // Batas kecepatan maksimum saat melewati celah.
    );

    // Membatasi kecepatan motor kanan selama melewati bagian garis yang terputus.
    motor_R = batas(
        motor_R,                           // Kecepatan motor kanan yang akan digunakan.
        MIN_MOTOR_SPEED,                   // Batas kecepatan minimum motor kanan.
        1.20                               // Batas kecepatan maksimum saat melewati celah.
    );

    // Menggerakkan kedua motor menggunakan kecepatan yang telah dibatasi.
    atur_motor(motor_L, motor_R);
}

// Melakukan pencarian garis ketika seluruh sensor tidak mendeteksi garis.
void cari_garis()
{
    // Memeriksa apakah arah terakhir garis berada di sebelah kiri.
    if (last_direction == -1)
    {
        // Memeriksa apakah tahap pencarian melengkung masih berlangsung.
        if (search_counter < SEARCH_ARC_STEPS)
        {
            // Menggerakkan robot melengkung ke kiri dengan memperlambat roda kiri.
            atur_motor(
                SEARCH_INNER_SPEED,        // Mengatur kecepatan roda kiri sebagai roda bagian dalam.
                SEARCH_OUTER_SPEED         // Mengatur kecepatan roda kanan sebagai roda bagian luar.
            );
        }
        else
        {
            // Melakukan putaran lebih tajam ke kiri jika garis belum ditemukan.
            atur_motor(
                SEARCH_REVERSE_SPEED,      // Menggerakkan roda kiri ke arah mundur.
                SEARCH_PIVOT_SPEED         // Menggerakkan roda kanan ke arah maju.
            );
        }
    }
    else
    {
        // Memeriksa apakah tahap pencarian melengkung masih berlangsung.
        if (search_counter < SEARCH_ARC_STEPS)
        {
            // Menggerakkan robot melengkung ke kanan dengan memperlambat roda kanan.
            atur_motor(
                SEARCH_OUTER_SPEED,        // Mengatur kecepatan roda kiri sebagai roda bagian luar.
                SEARCH_INNER_SPEED         // Mengatur kecepatan roda kanan sebagai roda bagian dalam.
            );
        }
        else
        {
            // Melakukan putaran lebih tajam ke kanan jika garis belum ditemukan.
            atur_motor(
                SEARCH_PIVOT_SPEED,        // Menggerakkan roda kiri ke arah maju.
                SEARCH_REVERSE_SPEED       // Menggerakkan roda kanan ke arah mundur.
            );
        }
    }

    // Menambah penghitung langkah pencarian garis.
    search_counter++;
}

// Fungsi utama yang dijalankan pertama kali ketika controller Webots dimulai.
int main()
{
    // Menginisialisasi sistem robot agar perangkat Webots dapat digunakan.
    wb_robot_init();

    // Mengambil perangkat motor kiri berdasarkan nama perangkat pada Webots.
    motor_kiri =
        wb_robot_get_device("left wheel motor");

    // Mengambil perangkat motor kanan berdasarkan nama perangkat pada Webots.
    motor_kanan =
        wb_robot_get_device("right wheel motor");

    // Mengambil perangkat sensor garis paling kiri berdasarkan nama perangkat.
    sensor_kiri =
        wb_robot_get_device("Kiri");

    // Mengambil perangkat sensor garis kiri tengah berdasarkan nama perangkat.
    sensor_kiri_tengah =
        wb_robot_get_device("Kiri_Tengah");

    // Mengambil perangkat sensor garis kanan tengah berdasarkan nama perangkat.
    sensor_kanan_tengah =
        wb_robot_get_device("Kanan_Tengah");

    // Mengambil perangkat sensor garis paling kanan berdasarkan nama perangkat.
    sensor_kanan =
        wb_robot_get_device("Kanan");

    // Memeriksa apakah perangkat motor kiri tidak berhasil ditemukan.
    if (motor_kiri == 0 ||
        // Memeriksa apakah perangkat motor kanan tidak berhasil ditemukan.
        motor_kanan == 0 ||
        // Memeriksa apakah sensor paling kiri tidak berhasil ditemukan.
        sensor_kiri == 0 ||
        // Memeriksa apakah sensor kiri tengah tidak berhasil ditemukan.
        sensor_kiri_tengah == 0 ||
        // Memeriksa apakah sensor kanan tengah tidak berhasil ditemukan.
        sensor_kanan_tengah == 0 ||
        // Memeriksa apakah sensor paling kanan tidak berhasil ditemukan.
        sensor_kanan == 0)
    {
        // Menampilkan pesan kesalahan jika ada perangkat yang tidak ditemukan.
        printf("ERROR: Periksa nama motor dan sensor!\n");

        // Membersihkan sistem Webots sebelum program dihentikan.
        wb_robot_cleanup();

        // Mengakhiri program dengan kode 1 karena terjadi kesalahan perangkat.
        return 1;
    }

    // Mengatur motor kiri ke mode kecepatan tanpa target posisi tertentu.
    wb_motor_set_position(motor_kiri, INFINITY);

    // Mengatur motor kanan ke mode kecepatan tanpa target posisi tertentu.
    wb_motor_set_position(motor_kanan, INFINITY);

    // Menghentikan kedua motor sebelum proses mengikuti garis dimulai.
    atur_motor(0.0, 0.0);

    // Mengaktifkan sensor paling kiri dengan interval pembacaan TIME_STEP.
    wb_distance_sensor_enable(sensor_kiri, TIME_STEP);

    // Mengaktifkan sensor kiri tengah dengan interval pembacaan TIME_STEP.
    wb_distance_sensor_enable(
        sensor_kiri_tengah,
        TIME_STEP
    );

    // Mengaktifkan sensor kanan tengah dengan interval pembacaan TIME_STEP.
    wb_distance_sensor_enable(
        sensor_kanan_tengah,
        TIME_STEP
    );

    // Mengaktifkan sensor paling kanan dengan interval pembacaan TIME_STEP.
    wb_distance_sensor_enable(sensor_kanan, TIME_STEP);

    // Menampilkan garis pemisah informasi awal pada console.
    printf("========================================\n");

    // Menampilkan nama sistem robot yang sedang dijalankan.
    printf(" ROBOT LINE FOLLOWER PID DIMULAI\n");

    // Menampilkan informasi bahwa sistem start dan finish telah diaktifkan.
    printf(" SISTEM START DAN FINISH AKTIF\n");

    // Menampilkan garis penutup informasi awal pada console.
    printf("========================================\n");

    // Menjalankan perulangan utama selama simulasi Webots masih aktif.
    while (wb_robot_step(TIME_STEP) != -1)
    {
        // Menambah jumlah langkah simulasi setiap kali perulangan berjalan.
        total_steps++;

        // Membaca kekuatan garis dari sensor paling kiri.
        double kiri =
            baca_kekuatan_garis(sensor_kiri);

        // Membaca kekuatan garis dari sensor kiri tengah.
        double kiri_tengah =
            baca_kekuatan_garis(sensor_kiri_tengah);

        // Membaca kekuatan garis dari sensor kanan tengah.
        double kanan_tengah =
            baca_kekuatan_garis(sensor_kanan_tengah);

        // Membaca kekuatan garis dari sensor paling kanan.
        double kanan =
            baca_kekuatan_garis(sensor_kanan);

        // Menghitung posisi garis berdasarkan bobot masing-masing sensor.
        // Sensor kiri memiliki bobot -3 karena berada paling kiri.
        // Sensor kiri tengah memiliki bobot -1.
        // Sensor kanan tengah memiliki bobot 1.
        // Sensor kanan memiliki bobot 3 karena berada paling kanan.
        double posisi =
            (kiri * -3.0) +
            (kiri_tengah * -1.0) +
            (kanan_tengah * 1.0) +
            (kanan * 3.0);

        // Menjumlahkan seluruh kekuatan pembacaan keempat sensor.
        double jumlah =
            kiri +
            kiri_tengah +
            kanan_tengah +
            kanan;

        // Menyiapkan nilai error baru sebelum dilakukan perhitungan posisi garis.
        double error_baru = 0.0;

        // Memeriksa apakah total pembacaan sensor cukup untuk dianggap sebagai garis.
        if (jumlah >= MIN_LINE_SIGNAL)
        {
            // Menghitung posisi rata-rata garis berdasarkan bobot dan kekuatan sensor.
            error_baru = posisi / jumlah;
        }

        // Memeriksa apakah seluruh sensor mendeteksi tanda hitam untuk finish.
        int marker_raw = deteksi_finish(
            kiri,                              // Mengirim pembacaan sensor kiri.
            kiri_tengah,                       // Mengirim pembacaan sensor kiri tengah.
            kanan_tengah,                      // Mengirim pembacaan sensor kanan tengah.
            kanan                              // Mengirim pembacaan sensor kanan.
        );

        // Mengaktifkan pemeriksaan finish setelah robot melewati jumlah langkah minimum.
        if (total_steps >= FINISH_MIN_STEPS_AFTER_START)
        {
            // Memeriksa apakah tanda finish terdeteksi pada pembacaan saat ini.
            if (marker_raw == 1)
            {
                // Menambah penghitung jika tanda finish berhasil terdeteksi.
                finish_counter++;
            }
            else
            {
                // Mengatur ulang penghitung jika tanda finish tidak lagi terdeteksi.
                finish_counter = 0;
            }

            // Memeriksa apakah tanda finish sudah terdeteksi sebanyak jumlah konfirmasi.
            if (finish_counter >= FINISH_CONFIRM_STEPS)
            {
                // Menandai bahwa robot telah mencapai garis finish.
                finish_reached = 1;

                // Menghentikan motor kiri dan kanan.
                atur_motor(0.0, 0.0);

                // Memberikan baris kosong sebelum informasi finish.
                printf("\n");

                // Menampilkan garis pembuka informasi finish.
                printf("========================================\n");

                // Menampilkan informasi bahwa robot telah mencapai finish.
                printf("             FINISH TERCAPAI!\n");

                // Menampilkan informasi bahwa robot telah berhenti.
                printf("             ROBOT BERHENTI\n");

                // Menampilkan jumlah langkah yang ditempuh robot sampai finish.
                printf(" Total langkah: %ld\n", total_steps);

                // Menampilkan garis penutup informasi finish.
                printf("========================================\n");

                // Menghentikan perulangan utama karena robot telah mencapai finish.
                break;
            }
        }

        // Memeriksa apakah total pembacaan sensor menunjukkan bahwa garis masih terdeteksi.
        if (jumlah >= MIN_LINE_SIGNAL)
        {
            // Memeriksa apakah robot sebelumnya kehilangan garis.
            if (line_was_lost == 1)
            {
                // Menggunakan error terbaru ketika garis berhasil ditemukan kembali.
                error = error_baru;

                // Menyamakan error sebelumnya dengan error terbaru agar perubahan derivative tidak melonjak.
                previous_error = error_baru;

                // Mengatur ulang penyaringan derivative setelah garis ditemukan kembali.
                derivative_filter = 0.0;

                // Mengatur ulang akumulasi integral setelah garis ditemukan kembali.
                integral = 0.0;

                // Menandai bahwa garis telah ditemukan kembali.
                line_was_lost = 0;
            }
            else
            {
                // Menghaluskan perubahan error dengan menggabungkan nilai lama dan nilai terbaru.
                error =
                    0.70 * error +
                    0.30 * error_baru;
            }

            // Memperbarui informasi arah terakhir garis berdasarkan error terbaru.
            perbarui_arah(error_baru);

            // Mengatur ulang penghitung celah karena garis sudah terdeteksi.
            gap_counter = 0;

            // Mengatur ulang penghitung pencarian karena garis sudah ditemukan.
            search_counter = 0;

            // Menghitung kontribusi P, I, dan D untuk menghasilkan koreksi PID.
            kendali_pid();

            // Mengatur kecepatan motor berdasarkan hasil koreksi PID dan besar belokan.
            kendali_belokan();
        }
        else
        {
            // Menandai bahwa garis sedang tidak terdeteksi oleh sensor.
            line_was_lost = 1;

            // Menambah penghitung langkah ketika robot kehilangan garis.
            gap_counter++;

            // Memeriksa apakah jumlah langkah kehilangan garis masih berada dalam batas celah.
            if (gap_counter <= GAP_FORWARD_STEPS)
            {
                // Mempertahankan arah gerakan sebelumnya untuk melewati garis putus-putus.
                lewati_celah();
            }
            else
            {
                // Melakukan pencarian garis jika batas langkah melewati celah sudah terlampaui.
                cari_garis();
            }
        }

        // Menampilkan jumlah langkah simulasi yang telah dilakukan.
        // Kiri menunjukkan pembacaan sensor paling kiri.
        // KRT menunjukkan pembacaan sensor kiri tengah.
        // KNT menunjukkan pembacaan sensor kanan tengah.
        // Kanan menunjukkan pembacaan sensor paling kanan.
        // Error menunjukkan penyimpangan posisi garis.
        // P menunjukkan kontribusi proportional.
        // I menunjukkan kontribusi integral.
        // D menunjukkan kontribusi derivative.
        // PID menunjukkan nilai koreksi akhir yang digunakan untuk mengatur motor.
        // Arah menunjukkan arah terakhir garis yang terdeteksi.
        // Marker menunjukkan status deteksi tanda finish.
        // Konfirmasi menunjukkan jumlah pembacaan finish berturut-turut.
        printf(
            "Langkah: %ld | "                  // Menampilkan jumlah langkah simulasi.
            "Kiri: %.2f | "                    // Menampilkan nilai sensor paling kiri.
            "KRT: %.2f | "                     // Menampilkan nilai sensor kiri tengah.
            "KNT: %.2f | "                     // Menampilkan nilai sensor kanan tengah.
            "Kanan: %.2f | "                   // Menampilkan nilai sensor paling kanan.
            "Error: %.2f | "                   // Menampilkan error posisi garis.
            "P: %.3f | "                       // Menampilkan kontribusi proportional.
            "I: %.3f | "                       // Menampilkan kontribusi integral.
            "D: %.3f | "                       // Menampilkan kontribusi derivative.
            "PID: %.3f | "                     // Menampilkan koreksi PID yang digunakan.
            "Arah: %d | "                      // Menampilkan arah terakhir garis.
            "Marker: %d | "                    // Menampilkan status deteksi marker finish.
            "Konfirmasi: %d\n",                // Menampilkan jumlah konfirmasi finish.

            total_steps,                       // Mengirim jumlah langkah ke format %ld.
            kiri,                              // Mengirim nilai sensor kiri ke format %.2f.
            kiri_tengah,                       // Mengirim nilai sensor KRT ke format %.2f.
            kanan_tengah,                      // Mengirim nilai sensor KNT ke format %.2f.
            kanan,                             // Mengirim nilai sensor kanan ke format %.2f.
            error,                             // Mengirim nilai error ke format %.2f.
            nilai_P,                           // Mengirim kontribusi P ke format %.3f.
            nilai_I,                           // Mengirim kontribusi I ke format %.3f.
            nilai_D,                           // Mengirim kontribusi D ke format %.3f.
            correction,                        // Mengirim koreksi PID ke format %.3f.
            last_direction,                    // Mengirim arah terakhir garis ke format %d.
            marker_raw,                        // Mengirim status marker ke format %d.
            finish_counter                     // Mengirim jumlah konfirmasi finish ke format %d.
        );
    }

    // Memeriksa apakah robot berhasil mencapai garis finish.
    if (finish_reached == 1)
    {
        // Menampilkan informasi bahwa simulasi satu putaran telah selesai.
        printf("Simulasi satu putaran telah selesai.\n");
    }

    // Membersihkan seluruh perangkat Webots setelah simulasi berakhir.
    wb_robot_cleanup();

    // Mengakhiri program dengan kode 0 yang menunjukkan program selesai.
    return 0;
}
