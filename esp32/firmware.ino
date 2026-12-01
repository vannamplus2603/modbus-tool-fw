/*
  =====================================================================
   MODBUS TOOL v2 - CÔNG CỤ TEST BIẾN TẦN / ĐỒNG HỒ ĐIỆN QUA RS-485
  =====================================================================
  Phần cứng: ESP32-S3 DevKitC (N16R8) + module RS485 HW-0519 (tự chuyển chiều) - BẢN ESP32
    GPIO17 = ESP gửi ra module, GPIO18 = ESP nhận về (ESP32-S3)
    Module A+/B- nối tới thiết bị (A-A, B-B), nên nối thêm GND chung

  Điện thoại vào WiFi "Modbus-Tool" / "12345678", mở 192.168.4.1/

  CHỨC NĂNG
   1. Trang chủ: BIẾN TẦN / ĐỒNG HỒ ĐIỆN / DÒ TÌM THIẾT BỊ + danh sách thiết bị đã lưu
   2. Biến tần: chọn hãng (tự điền baud/khung mặc định), Slave ID, chế độ CHỈ ĐỌC
      - Theo dõi: tần số ra/đặt, dòng, áp ra, áp DC, mã lỗi, trạng thái + biểu đồ 60 giây
      - Điều khiển: chạy thuận/nghịch, dừng, reset lỗi, đặt Hz
      - Đọc/ghi THÔNG SỐ THEO MÃ của hãng (P01, H30, Pr.79, 502, b1-01 = địa chỉ hex...)
      - Đọc/ghi THANH GHI bất kỳ
   3. Đồng hồ Schneider PM2200, PM710/PM750 (dòng PM700), Selec MFM383A: tần số, áp, dòng, kW, cos phi, kWh
   4. Dò tìm: quét Slave ID theo các baud + khung truyền đã chọn
   5. Lưu tối đa 8 thiết bị (tên, hãng, ID, baud, khung) - bấm là mở ngay
   6. Điều khiển qua máy tính: Serial Monitor 115200 (Newline), gõ "help"
   7. SAO LƯU / SO SÁNH / KHÔI PHỤC thông số biến tần (file CSV, tải về / tải lên)
   8. CHẨN ĐOÁN LỖI: đọc lỗi hiện tại + lịch sử lỗi, dịch ra tên lỗi, nguyên nhân, cách kiểm tra
  ARDUINO IDE (gói "esp32 by Espressif"): Board = ESP32S3 Dev Module, Flash Size = 16MB, PSRAM = OPI PSRAM,
      Partition Scheme = loại có SPIFFS/LittleFS lớn, USB CDC On Boot = Disabled (Serial Monitor qua cổng USB-C "COM/UART")
  Modbus chạy riêng nhân 0, web chạy nhân 1 -> web không bị đứng khi chờ biến tần.

  Hãng có sẵn: Delta VFD-M, Yaskawa V1000, Yaskawa Series 7, Fuji FRENIC (>=30 kW / <=22 kW), Yaskawa 1000 máy lớn (S1000/A1000),
               Mitsubishi FR-D700, Danfoss VLT 2800/FCD 300, Danfoss FC 301/302, Allen-Bradley PowerFlex 4
  Đã chạy thực tế: Delta VFD-M (đọc + điều khiển), Yaskawa Series 7 (đọc, đặt tần số, lệnh chạy).
  Đã đối chiếu manual (19/11/2026): Yaskawa V1000 (SIEP C710606 18D), Yaskawa G7 (TM.G7.11),
  Fuji (RS-485 User's Manual 24A7-E-0082), Danfoss FCD 300 (MG.04.B8.02: thông số nhóm 5xx, control word).
  Chưa đối chiếu: Mitsubishi (file manual chỉ có mục lục), PowerFlex 4 bảng thanh ghi, Danfoss bảng Modbus.

  Thư viện: ModbusMaster (Doc Walker). WiFi/WebServer/LittleFS/EEPROM có sẵn trong gói ESP32.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ModbusMaster.h>
#include <EEPROM.h>
#include <LittleFS.h>
#include <Update.h>
#include <HTTPClient.h>
#include <HTTPUpdate.h>
#include <WiFiClientSecure.h>

// ---------- Cấu hình chung ----------
const char* AP_SSID = "Modbus-Tool";
const char* AP_PASS = "12345678";
// PHIÊN BẢN: mỗi lần phát hành bản mới qua Internet phải TĂNG số này (dạng năm.tháng.ngày + chữ), và ghi đúng số này vào version.txt
const char* FW_VER = "2026.12.01m";
// ---- CỔNG RS485: UART PHẦN CỨNG Serial1 của ESP32-S3 ----
//   GPIO18 = ESP nhận  (nối chân RXD / RO của module 485)
//   GPIO17 = ESP gửi   (nối chân TXD / DI của module 485)
//   Module 485: VCC -> 3V3, GND -> GND.  Serial (cổng USB-C "COM/UART") dùng cho Serial Monitor 115200.
const int   RS485_RX = 18;
const int   RS485_TX = 17;
const float FREQ_MAX_HZ = 60.0;        // chặn đặt tần số quá mức khi test
const uint16_t NA = 0xFFFF;            // "không có"

// =====================================================================
//  HỒ SƠ HÃNG
// =====================================================================
// parKind: cách đổi MÃ THÔNG SỐ -> địa chỉ Modbus (làm ở trang web)
//   0 = nhập thẳng địa chỉ   1 = Delta VFD-M (Pnn -> nn)
//   2 = Fuji (chữ nhóm + số)  3 = Yaskawa (nhập cột "Addr Hex" trong manual)
//   4 = Mitsubishi (Pr.N -> 41000+N)   5 = Danfoss VLT 2800 (N x 10 - 1, 32 bit)
//   6 = Danfoss FC (xx-yy -> xxyy x 10 - 1, 32 bit)
struct Brand {
  const char* name;
  uint16_t regCmd, cmdFwd, cmdRev, cmdStop;   // regCmd = NA: không điều khiển bằng thanh ghi
  uint16_t regFreq; float freqMul;
  uint16_t regReset, valReset; bool resetRelease;
  // Kiểu đọc khối liền (indiv = false)
  uint16_t monStart; uint8_t monCount;
  int8_t   iErr, iStatus, iFcmd, iFout, iIout, iVout, iVdc;
  float    divF, divI, divV, divVdc;
  // Kiểu đọc từng địa chỉ (indiv = true)
  bool     indiv, wide32;
  uint16_t aErr, aStatus, aFcmd, aFout, aIout, aVout, aVdc;
  bool     coilCtl;                    // Danfoss: điều khiển bằng coil
  uint32_t defBaud; uint8_t defFr;     // gợi ý khi chọn hãng (khung: 0=8N1 1=8N2 2=8E1 3=8O1)
  uint8_t  parKind;
  const char* note;                    // cài đặt cần làm trên biến tần
  const char* parHint;                 // ví dụ mã thông số
};

const Brand BRANDS[] = {
  // 0 ---- Delta VFD-M (ĐÃ CHẠY THỰC TẾ) ----
  { "Delta VFD-M",
    0x2000, 0x0012, 0x0022, 0x0001,  0x2001, 100.0,  0x2002, 0x0002, false,
    0x2100, 7,  0, 1, 2, 3, 4, 6, 5,  100.0, 10.0, 10.0, 10.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 1, 1,
    "P88 = Slave ID, P89 = 01 (9600), P92 = 03 (RTU 8N2). Dieu khien: P00 = 03, P01 = 03. Tat bat lai",
    "P89 (gia dinh dia chi = so P, thu doc P89 phai ra 1)" },

  // 1 ---- Yaskawa V1000 (MEMOBUS) - đã đối chiếu V1000 Technical Manual SIEP C710606 18D, phụ lục C ----
  //   Chỉ hỗ trợ FC03/08/10H (KHÔNG có FC06) -> tool ghi bằng FC16.
  //   0001H (H5-12 = 0): bit0 chạy thuận, bit1 chạy nghịch, bit3 reset lỗi. 0002H tần số (o1-03 = 0: 0.01 Hz)
  //   0020H trạng thái, 0021H bit lỗi, 0023H F đặt, 0024H F ra, 0025H áp ra 0.1 V, 0026H dòng (0.01 A máy nhỏ,
  //   0.1 A từ 2A0056 / 4A0031), 0031H áp DC 1 V -> đọc khối 0020H x18
  { "Yaskawa V1000 (CIMR-VA/VT nho)",
    0x0001, 0x0001, 0x0002, 0x0000,  0x0002, 100.0,  0x0001, 0x0008, true,
    0x0020, 18,  1, 0, 3, 4, 6, 5, 17,  100.0, 100.0, 10.0, 1.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 0, 3,
    "H5-01 = Slave ID (hex, mac dinh 1F = 31), H5-02 = 3 (9600), H5-03 = 0 (8N1), H5-07 = 1, H5-12 = 0, o1-03 = 0. Dieu khien: b1-01 = 2 (tan so), b1-02 = 2 (lenh chay). Noi R+ voi S+, R- voi S-. Tat bat lai",
    "Nhap cot Addr Hex trong manual, vd H5-02 = 426" },

  // 2 ---- Yaskawa Series 7 (G7/F7/S7/P7) - đã đối chiếu G7 Modbus Communication Manual TM.G7.11 ----
  //   0001h: bit0 = CHẠY (0 dừng, 1 chạy), bit1 = CHIỀU (0 thuận, 1 nghịch) -> nghịch = 0003h (khác V1000!)
  //   0026h dòng ra 0.01 A, 0025h áp ra 0.1 V, 0031h áp DC 1 V. Hỗ trợ FC 03/06/08/10h
  { "Yaskawa Series 7",
    0x0001, 0x0001, 0x0003, 0x0000,  0x0002, 100.0,  0x0001, 0x0008, true,
    0x0020, 18,  1, 0, 3, 4, 6, 5, 17,  100.0, 100.0, 10.0, 1.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 0, 3,
    "H5-01 = Slave ID (hex, mac dinh 1F = 31), H5-02 = 3 (9600), H5-03 = 0 (8N1), H5-05 = 0, H5-07 = 1 (RS485 2 day), o1-03 = 0. Dieu khien: b1-01 = 2, b1-02 = 2 (KHONG de 3 = option card -> bao CALL). Noi R+ voi S+, R- voi S-. Tat bat lai",
    "Nhap cot Addr Hex trong manual" },

  // 3 ---- Fuji FRENIC (Ace / MEGA / Multi) >= 30 kW ----
  //   Đối chiếu FRENIC RS-485 User's Manual 24A7-E-0082 (Mini/Eco/Multi/MEGA; Ace dùng cùng mã S/M/W/y).
  //   Địa chỉ = nhóm << 8 | số (S = 07h, M = 08h, W = 0Fh). S06 lệnh: bit0 FWD, bit1 REV, bit15 RST.
  //   S05 tần số 0.01 Hz. Đọc từng địa chỉ: M09 F ra, M05 F đặt, W05 dòng (A: 0.1 A khi >= 30 kW,
  //   0.01 A khi <= 22 kW - data format [19]), M12 áp ra 0.1 V, M21 áp DC 1 V, M14 trạng thái, M16 lỗi gần nhất
  { "Fuji FRENIC Mini/Eco/Multi/MEGA/Ace >=30kW",
    0x0706, 0x0001, 0x0002, 0x0000,  0x0705, 100.0,  0x0706, 0x8000, true,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 10.0, 10.0, 1.0,
    true, false, 0x0810, 0x080E, 0x0805, 0x0809, 0x0F05, 0x080C, 0x0815,
    false, 9600, 1, 2,
    "Cong 2 (chan DX+/DX-, MEGA / Eco / Ace): y11 = Slave ID, y14 = 2 (9600), y16 = 0 (8N2) hoac 3 (8N1), y20 = 0 (Modbus RTU), dieu khien H30 = 8. Cong 1 (RJ45 ban phim, Mini / Multi): y01 = Slave ID, y04 = 2, y06, y10 = 0, dieu khien H30 = 3. Tat bat lai",
    "H30, F07, y14, M09..." },

  // 4 ---- Mitsubishi FR-D700: thanh ghi 4xxxx, gửi đi = số - 40001 ----
  { "Mitsubishi FR-D700/E700 (cong PU)",
    8, 0x0002, 0x0004, 0x0000,  13, 100.0,  1, 0x9696, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 100.0, 10.0, 10.0,
    true, false, NA, 8, 204, 200, 201, 202, 207,
    false, 9600, 2, 4,
    "Pr.117 = Slave ID, Pr.118 = 96, Pr.120 = 2 (8E1), Pr.122 = 9999, Pr.549 = 1. Dieu khien: che do NET (Pr.79/Pr.340). Tat bat lai",
    "Pr.79, Pr.7, Pr.549..." },

  // 5 ---- Danfoss VLT 2800: thông số x10 - 1, 32 bit; điều khiển bằng coil ----
  { "Danfoss VLT 2800/FCD300 (Modbus)",
    NA, 0, 0, 0,  NA, 1.0,  NA, 0, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  10.0, 100.0, 10.0, 1.0,
    true, true, 5379, NA, NA, 5179, 5199, 5239, 5249,
    true, 9600, 0, 5,
    "561 = [3] Modbus RTU, 500 = Slave ID, 501 = [5] 9600, 570 = [2] 8N1 ([0] = 8E1), 512 = [1] FC profile. Dieu khien: 502-508 = [1] Serial port hoac [3] Logic or. Day 68 (+) / 69 (-); FCD 300: P (+) / N (-)",
    "202, 207, 518, 520..." },

  // 6 ---- Danfoss FC 301 / FC 302 (VLT AutomationDrive), cũng dùng được cho FC 102/202 ----
  //   Thông số xx-yy -> số thanh ghi xxyy*10, địa chỉ gửi = số đó - 1, giá trị 32 bit
  //   16-13 tần số (0.1 Hz), 16-14 dòng (0.01 A), 16-12 áp motor (0.1 V), 16-30 áp DC (1 V),
  //   16-03 status word, 16-90 alarm word. Hệ số chia = GIẢ ĐỊNH theo conversion index -> đối chiếu LCP
  //   Điều khiển: control word thanh ghi 50000 (gửi 49999), tốc độ đặt 50010 (gửi 50009),
  //   16384 = 100% của 3-03 (giả định 50 Hz -> 1 Hz = 327.68)
  { "Danfoss FC 301/302",
    49999, 0x047C, 0x847C, 0x043C,  50009, 327.68,  49999, 0x04BC, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  10.0, 100.0, 10.0, 1.0,
    true, true, 16899, 16029, NA, 16129, 16139, 16119, 16299,
    false, 9600, 2, 6,
    "8-30 = Modbus RTU, 8-31 = Slave ID, 8-32 = baud, 8-33 = Even/1 stop (8E1). Dieu khien: 8-10 = FC profile, 8-02 = FC Port. Day 68 (+) / 69 (-)",
    "16-13, 3-41, 1-20... (dang xx-yy)" },

  // 7 ---- Fuji FRENIC <= 22 kW: giống trên, dòng W05 đơn vị 0.01 A ----
  { "Fuji FRENIC Mini/Eco/Multi/MEGA/Ace <=22kW",
    0x0706, 0x0001, 0x0002, 0x0000,  0x0705, 100.0,  0x0706, 0x8000, true,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 100.0, 10.0, 1.0,
    true, false, 0x0810, 0x080E, 0x0805, 0x0809, 0x0F05, 0x080C, 0x0815,
    false, 9600, 1, 2,
    "Cong 2 (chan DX+/DX-, MEGA / Eco / Ace): y11 = Slave ID, y14 = 2 (9600), y16 = 0 (8N2) hoac 3 (8N1), y20 = 0 (Modbus RTU), dieu khien H30 = 8. Cong 1 (RJ45 ban phim, Mini / Multi): y01 = Slave ID, y04 = 2, y06, y10 = 0, dieu khien H30 = 3. Tat bat lai",
    "H30, F07, y14, M09..." },

  // 8 ---- Allen-Bradley PowerFlex 4 / 40 (22A / 22B) ----
  //   Đã đối chiếu PowerFlex 40 User Manual FRN 1.xx-6.xx (22B-UM001) phụ lục C: 2000h (8192) lệnh,
  //   2001h (8193) tần số xxx.x Hz, 2100h trạng thái, 2101h mã lỗi, 2103h tần số ra; thông số dNNN/PNNN/ANNN = địa chỉ NNN.
  //   A103 = 3 (9600, mặc định), A104 mặc định 100, A107 = 0 (8N1). Jog: bit2, tần số jog A078 (0.1 Hz)
  //   Đối chiếu thêm 22B-UM001J (09/2025) chị gửi: d001/d002 0.1 Hz, d003 0.01 A, d004 1 V (KHÔNG phải 0.1 V), d005 1 V DC,
  //   d006 bit0 chạy, bit1 thuận. FC 03/06/16. RJ45 chỉ nối chân 4, 5; mass mạng nối chung chân I/O 04
  //   Lệnh 2000h: bit0 dừng, bit1 chạy, bit3 xoá lỗi, bit4-5: 01 thuận, 10 nghịch
  //   Đọc d001..d009: F ra, F đặt, dòng 0.01 A, áp ra 0.1 V, DC bus 1 V, trạng thái, lỗi 1
  { "Allen-Bradley PowerFlex 4 / 40",
    0x2000, 0x0012, 0x0022, 0x0001,  0x2001, 10.0,  0x2000, 0x0008, false,
    0x0001, 9,  6, 5, 1, 0, 2, 3, 4,  10.0, 100.0, 1.0, 1.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 0, 7,
    "A104 = Slave ID (MAC DINH 100 - do tim phai de ID den 100), A103 = 3 (9600), A107 = 0 (RTU 8-N-1). Dieu khien: P036 = 5 (Comm Port), P038 = 5 (Comm Port). Cong RJ45 (DSI) CHI noi chan 4, 5 (chan khac co nguon), khong doc duoc thi dao 2 day. GND mang = chan 04. Tat bat lai",
    "d001, P039, A104..." },

  // 9 ---- Yaskawa dòng 1000 máy lớn (S1000, A1000, V1000 từ 2A0056 / 4A0031 trở lên) ----
  //   Cùng bảng MEMOBUS với V1000 (0001H/0002H/0020H...), chỉ khác dòng 0026H đơn vị 0.1 A.
  //   S1000 (CIMR-SB...) chưa có manual riêng -> dùng bảng chung dòng 1000, đối chiếu khi test.
  { "Yaskawa 1000 may lon",
    0x0001, 0x0001, 0x0002, 0x0000,  0x0002, 100.0,  0x0001, 0x0008, true,
    0x0020, 18,  1, 0, 3, 4, 6, 5, 17,  100.0, 10.0, 10.0, 1.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 0, 3,
    "S1000 / A1000 / V1000 lon: H5-01 = Slave ID (hex, mac dinh 1F = 31), H5-02 = 3 (9600), H5-03 = 0 (8N1), H5-07 = 1, H5-12 = 0, o1-03 = 0. Dieu khien: b1-01 = 2, b1-02 = 2. Noi R+ voi S+, R- voi S-. Tat bat lai",
    "Nhap cot Addr Hex trong manual" },

  // 10 ---- Danfoss VLT 2800 đời cũ chạy FC protocol (KHÔNG phải Modbus) - ĐÃ ĐỌC THỰC TẾ ID 3 / 9600 ----
  //      Chỉ đọc: 518 Hz, 520 A, 524 V, 525 V DC, 534 status word, 538 alarm word
  { "Danfoss VLT 2800 FC protocol (doi cu)",
    NA, 0, 0, 0,  NA, 1.0,  NA, 0, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  10.0, 100.0, 10.0, 1.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 2, 8,
    "Giao thuc FC cua Danfoss (khong phai Modbus), khung 8E1. 500 = dia chi, 501 = [5] 9600, 512 = [1] FC protocol. Day 68 (+) / 69 (-). Dieu khien qua 485: 502-508 = [1] Serial port hoac [3] Logic or (506 cho phep dao chieu), chan 27 noi 24V neu 502 = Logic and. Tan so dat theo 204 (min) - 205 (max). Bo tick Chi doc de dieu khien",
    "518 hoac 615[1] (so thong so, [index] cho mang)" },
  // 11 ---- Toshiba VF-S15 / nC3 / MB1 / S11 / AS1 / FS1 (Modbus RTU, F829 = 1) ----
  //   Đối chiếu VF-S15 RS485 Communication Function Instruction Manual E6581913 (mục 5, 8.1, 8.2):
  //   số "communication number" = địa chỉ Modbus (hex), vd ACC = 0009H, F260 = 0260H. FC03/06/10H, ghi = RAM + EEPROM
  //   FA00 lệnh: bit15 ưu tiên lệnh, bit14 ưu tiên tần số, bit10 chạy, bit9 nghịch, bit8 jog, bit13 reset
  //   FA01 tần số 0.01 Hz. FD00 F ra 0.01 Hz, FD01 trạng thái (bit8 jog, bit9 nghịch, bit10 chạy, bit1 trip),
  //   FD03 dòng ra 0.01 % (% định mức, KHÔNG phải A), FD05 áp ra 0.01 %, FC90 mã lỗi hiện tại
  //   Các dòng khác (nC3, MB1, S11, AS1, FS1) cùng kiểu bảng Toshiba -> đối chiếu khi thử
  { "Toshiba VF-S15/nC3/MB1/S11/AS1/FS1",
    0xFA00, 0xC400, 0xC600, 0xC000,  0xFA01, 100.0,  0xFA00, 0xA000, true,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 100.0, 100.0, 1.0,
    true, false, 0xFC90, 0xFD01, NA, 0xFD00, 0xFD03, 0xFD05, NA,
    false, 19200, 2, 9,
    "F829 = 1 (Modbus RTU), F802 = Slave ID (mac dinh 0 = khong dung duoc, dat 1..247), F800 = 4 (19200, mac dinh) / 3 (9600), F801 = 1 (Even, mac dinh) / 0 (None). Dieu khien: CMOD = 2, FMOD = 4 (tool tu bat uu tien lenh khi chay). Tat bat lai. Dong ra / ap ra doc ra % (khong phai A / V)",
    "F260, F800, 0009 (ACC)... (so communication number)" },

  // 12 ---- Mitsubishi FR-A700 / F700: Modbus ở CHÂN RS-485 (cổng PU chỉ chạy giao thức Mitsubishi) ----
  //   Cùng bảng thanh ghi với FR-D700 (40009 lệnh, 40014 tần số, 40201.. số đọc, 41000+Pr). Dòng 0.01 A (máy lớn 0.1 A)
  { "Mitsubishi FR-A700/F700 (chan RS-485)",
    8, 0x0002, 0x0004, 0x0000,  13, 100.0,  1, 0x9696, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 100.0, 10.0, 10.0,
    true, false, NA, 8, 204, 200, 201, 202, 207,
    false, 9600, 2, 4,
    "Chan RS-485 (RDA, RDB, SDA, SDB, SG): noi RDA-SDA ra A+, RDB-SDB ra B-. Pr.331 = Slave ID, Pr.332 = 96 (9600), Pr.334 = 2 (Even), Pr.539 = 9999, Pr.549 = 1 (Modbus). Dieu khien: Pr.79 = 0, Pr.340 = 1 (NET), Pr.338 = 0, Pr.339 = 0. Tat bat lai",
    "Pr.79, Pr.7, Pr.331..." },

  // 13 ---- Mitsubishi FR-A800 / F800 (chân RS-485) và FR-E800 (cổng PU) ----
  //   ĐÃ ĐỐI CHIẾU FR-A800 Instruction Manual (Detailed) IB-0600503ENG-B mục 5.15.2, 5.15.6:
  //   Modbus chỉ dùng ở chân RS-485 (Pr.549 = 1). Pr.331 trạm (mặc định 0 = broadcast, không trả lời -> đặt 1..247),
  //   Pr.332 = 96, Pr.334: 0 = 8N2, 1 = 8O1, 2 = 8E1 (mặc định). Pr.539 kiểm tra mất truyền thông.
  //   40002 reset (ghi số bất kỳ), 40009 lệnh: bit1 thuận, bit2 nghịch / trạng thái: bit0 chạy, bit1 thuận, bit2 nghịch, bit7 lỗi
  //   40014 tần số (RAM), 40201 F ra 0.01 Hz, 40202 dòng 0.01 A (<= 55K; 0.1 A từ 75K), 40203 áp ra 0.1 V, 40205 F đặt, 40208 áp DC 0.1 V
  //   Pr.0..999 = 41000 + Pr, Pr.1000..1359 = 44000 + Pr. Lịch sử lỗi 40501..40508
  { "Mitsubishi FR-A800/F800/E800",
    8, 0x0002, 0x0004, 0x0000,  13, 100.0,  1, 0x9696, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 100.0, 10.0, 10.0,
    true, false, NA, 8, 204, 200, 201, 202, 207,
    false, 9600, 2, 4,
    "A800 / F800: chan RS-485 (SDA1-RDA1 ra A+, SDB1-RDB1 ra B-, may cuoi day gat cong tac dien tro sang 100 ohm). Pr.331 = Slave ID (mac dinh 0 = khong tra loi, dat 1..247), Pr.332 = 96, Pr.334 = 2 (8E1, mac dinh) / 0 (8N2), Pr.539 = 9999, Pr.549 = 1. Co card truyen thong: Pr.550 = 1. E800: cong PU, Pr.117 / Pr.118 / Pr.120. Dieu khien: Pr.79 = 0, Pr.340 = 1 (NET). Tat bat lai",
    "Pr.79, Pr.7, Pr.549..." },

  // 14 ---- Mitsubishi A700 / F700 / A800 / F800 máy lớn (A820 >= 75K, A840 >= 75K): dòng 40202 đơn vị 0.1 A ----
  { "Mitsubishi A700/A800/F800 >=75kW",
    8, 0x0002, 0x0004, 0x0000,  13, 100.0,  1, 0x9696, false,
    0, 0,  -1, -1, -1, -1, -1, -1, -1,  100.0, 10.0, 10.0, 10.0,
    true, false, NA, 8, 204, 200, 201, 202, 207,
    false, 9600, 2, 4,
    "Giong muc A800/F800 (chan RS-485, Pr.331 / Pr.332 / Pr.334 / Pr.549 = 1), chi khac dong dien don vi 0.1 A (may tu 75 kW)",
    "Pr.79, Pr.7, Pr.549..." },

  // 15 ---- Allen-Bradley PowerFlex 523 (25A) / 525 (25B) ----
  //   Đối chiếu 520-UM001 (phụ lục C + danh sách thông số): FC 03/06/16. 2000H lệnh (bit0 dừng, bit1 chạy, bit2 jog,
  //   bit3 xoá lỗi, bit5-4: 01 thuận / 10 nghịch). 2001H tần số 0.01 Hz (PF40 là 0.1 Hz!).
  //   Đọc khối 2100H x7: 2100H trạng thái (bit1 chạy, bit3 quay thuận, bit7 lỗi), 2101H mã lỗi, 2102H F đặt 0.01 Hz,
  //   2103H F ra 0.01 Hz, 2104H dòng 0.01 A, 2105H áp DC 1 V, 2106H áp ra 0.1 V. Thông số = địa chỉ số (b001 = 1, A431 = 431)
  //   P046 = 3, P047 = 3 (Serial/DSI). C123 = 3 (9600, mặc định), C124 mặc định 100, C127 = 0 (8N1). Jog A431 (0.01 Hz)
  { "Allen-Bradley PowerFlex 523/525",
    0x2000, 0x0012, 0x0022, 0x0001,  0x2001, 100.0,  0x2000, 0x0008, false,
    0x2100, 7,  1, 0, 2, 3, 4, 6, 5,  100.0, 100.0, 10.0, 1.0,
    false, false, NA, NA, NA, NA, NA, NA, NA,
    false, 9600, 0, 10,
    "C124 = Slave ID (MAC DINH 100), C123 = 3 (9600), C127 = 0 (RTU 8-N-1), C121 = 0 (luu). Dieu khien: P046 = 3, P047 = 3 (Serial/DSI). Cong RJ45 CHI noi chan 4, 5, khong doc duoc thi dao 2 day. Tat bat lai",
    "b001, P041, A431, C124..." },
};
const uint8_t BRAND_COUNT = sizeof(BRANDS) / sizeof(BRANDS[0]);

// ---------- Hồ sơ đồng hồ điện (đặt ở đây để Arduino IDE tạo prototype đúng) ----------
struct Meter {
  const char* name;
  uint16_t hz, vln, vll, ia, kw, pf, i1, i2, i3, v12, v23, v31, v1n, v2n, v3n, kwh;   // NA = không có
  bool     fc04;       // true = đọc bằng function 04 (input register 3xxxx)
  bool     minus1;     // gợi ý: có trừ 1 hay không (trang web tự tick khi chọn model)
  uint16_t pa, pb, pc; // công suất tác dụng từng pha (kW, float32), NA = không có
  uint8_t  kwhType;    // 0 = float32 kWh, 1 = INT64 Wh (4 thanh ghi)
};
const Meter METERS[] = {
  // 0: PM2200 - 3110 Hz và 3192 PF Schneider xác nhận; còn lại theo bảng chung (PM3200) -> đối chiếu
  //    3054/3056/3058 kW pha A/B/C, 3204 điện năng tác dụng nhận (Active Energy Delivered) INT64 Wh
  //    (cùng bảng PM5000 / PM3200 / PowerTag; Schneider FAQ: vùng float 2700 cần đảo word -> dùng INT64 cho chắc)
  { "Schneider PM2200", 3110, 3036, 3026, 3010, 3060, 3192, 3000, 3002, 3004, 3020, 3022, 3024, 3028, 3030, 3032, 3204, false, true,
    3054, 3056, 3058, 1 },
  // 1: PM710 / PM750 (dòng PM700 có cổng RS-485) - khối float 1000..1065
  //    1054..1064 (áp từng pha) suy theo thứ tự bảng -> đối chiếu
  { "Schneider PM710/PM750", 1020, 1016, 1014, 1018, 1006, 1012, 1034, 1036, 1038, 1054, 1056, 1058, 1060, 1062, 1064, 1000, false, true,
    NA, NA, NA, 0 },
  // 2: Selec MFM383A (input register, function 04, offset 0-based, float 2 thanh ghi)
  //    0 V1N, 2 V2N, 4 V3N, 6 VLN TB, 8 V12, 10 V23, 12 V31, 14 VLL TB, 16-20 I1-I3, 22 I TB,
  //    42 kW tổng, 54 PF TB, 56 tần số, 58 kWh. 4, 10, 12 suy theo thứ tự bảng -> đối chiếu
  //    24/26/28 kW pha 1/2/3 suy theo thứ tự bảng -> đối chiếu
  { "Selec MFM383A", 56, 6, 14, 22, 42, 54, 16, 18, 20, 8, 10, 12, 0, 2, 4, 58, true, false,
    24, 26, 28, 0 },
};
const uint8_t METER_COUNT = sizeof(METERS) / sizeof(METERS[0]);

// ---------- Đồng hồ nhiệt RKC: bảng mã + dữ liệu (đặt trước mọi hàm để Arduino IDE tạo prototype đúng) ----------
struct TcPar { const char* id; uint8_t reg; uint8_t kind; bool ro; const char* name; };
// kind: 0 = số lẻ theo dải đo (như PV), 1 = luôn 1 số lẻ, 2 = số nguyên.   reg 0xFF = bản Modbus không có
const TcPar TC_PARS[] = {
  {"M1", 0x00, 0, true,  "Nhiet do do PV"},
  {"M2", 0x01, 1, true,  "Dong CT1 (A)"},
  {"M3", 0x02, 1, true,  "Dong CT2 (A)"},
  {"AA", 0x03, 2, true,  "Canh bao 1 (1 = dang bao)"},
  {"AB", 0x04, 2, true,  "Canh bao 2 (1 = dang bao)"},
  {"B1", 0x05, 2, true,  "Dut cam bien (1 = dut)"},
  {"ER", 0xFF, 2, true,  "Ma loi (0 = binh thuong)"},
  {"S1", 0x06, 0, false, "Nhiet do dat SV"},
  {"A1", 0x07, 0, false, "Cai canh bao 1"},
  {"A2", 0x08, 0, false, "Cai canh bao 2"},
  {"A3", 0x09, 1, false, "Canh bao dut dien tro 1 (A)"},
  {"A4", 0x0A, 1, false, "Canh bao dut dien tro 2 (A)"},
  {"A5", 0x0B, 2, false, "Canh bao vong dieu khien LBA"},
  {"A6", 0x0C, 1, false, "Vung chet LBA"},
  {"G1", 0x0D, 2, false, "Tu do PID AT (1 = chay)"},
  {"G2", 0x0E, 2, false, "Self-tuning ST (1 = chay)"},
  {"P1", 0x0F, 0, false, "Dai ti le P (nong)"},
  {"I1", 0x10, 2, false, "Tich phan I (giay)"},
  {"D1", 0x11, 2, false, "Vi phan D (giay)"},
  {"W1", 0x12, 2, false, "Chong bao hoa ARW (%)"},
  {"T0", 0x13, 2, false, "Chu ky ngo ra nong (giay)"},
  {"P2", 0x14, 2, false, "Dai P lanh (% cua P nong)"},
  {"V1", 0x15, 0, false, "Vung chet nong/lanh"},
  {"T1", 0x16, 2, false, "Chu ky ngo ra lanh (giay)"},
  {"PB", 0x17, 0, false, "Bu sai so PV (PV bias)"},
  {"LK", 0x18, 2, false, "Khoa phim (0 = khong khoa)"},
  {"SR", 0x19, 2, false, "RUN/STOP (0 = RUN, 1 = STOP)"},
  {"EB", 0xFF, 2, false, "Luu EEPROM (0 = luu, 1 = khong luu)"},
  {"EM", 0xFF, 2, true,  "EEPROM khop RAM (1 = khop)"},
};
const uint8_t TC_NPAR = sizeof(TC_PARS) / sizeof(TC_PARS[0]);
const uint8_t TC_MAX = 8;
struct { uint8_t proto = 0; uint32_t baud = 9600; uint8_t fr = 0, dec = 1; String ids = "0", names = ""; } tcc;
struct TcDev {
  uint8_t id = 0, proto = 0, fails = 0, dd = 1, slow = 0; bool ok = false; String name;
  float pv = NAN, sv = NAN, a1 = NAN, a2 = NAN; int al1 = -1, al2 = -1, bo = -1, sr = -1, at = -1, er = -1;
} tcd[TC_MAX];
uint8_t tcN = 0; String tcMsg = "San sang";
struct { bool on = false; uint8_t from = 0, to = 99, cur = 0; String found; } tcs;


#define rs485 Serial1
#define LOG Serial
typedef uint32_t SerCfg;
const SerCfg FRAMES[] = { SERIAL_8N1, SERIAL_8N2, SERIAL_8E1, SERIAL_8O1, SERIAL_7E1, SERIAL_7O1 };   // 4, 5: đồng hồ nhiệt RKC bIT 2 / 4

// =====================================================================
//  BỘ NHỚ (EEPROM)
// =====================================================================
struct Conn { uint8_t brand, id, fr, ro; uint32_t baud; };     // một kết nối
struct Dev  { char name[16]; uint8_t type; Conn c; };          // type 0 = biến tần, 1 = đồng hồ, 0xFF = trống
const uint8_t DEV_MAX = 8;
struct Saved { uint8_t magic; Conn inv; Conn pm; Dev devs[DEV_MAX]; };
const uint8_t MAGIC = 0x61;
Saved cfg;

void loadCfg() {
  EEPROM.begin(512);
  EEPROM.get(0, cfg);
  bool bad = cfg.magic != MAGIC || cfg.inv.brand >= BRAND_COUNT || cfg.inv.fr > 3 || cfg.pm.fr > 3 || cfg.pm.brand >= METER_COUNT;
  if (bad) {
    memset(&cfg, 0, sizeof(cfg));
    cfg.magic = MAGIC;
    cfg.inv = {0, 1, 1, 1, 9600};      // Delta, ID 1, 8N2, chỉ đọc
    cfg.pm  = {0, 2, 2, 1, 9600};      // PM2200, ID 2, 8E1, trừ 1
    for (uint8_t i = 0; i < DEV_MAX; i++) cfg.devs[i].type = 0xFF;
  }
}
void saveCfg() { EEPROM.put(0, cfg); EEPROM.commit(); }

// =====================================================================
//  MODBUS
// =====================================================================
void rsBegin(uint32_t baud, SerCfg c) {
  rs485.setRxBufferSize(512);
  rs485.begin(baud, c, RS485_RX, RS485_TX);
}
ModbusMaster node;
WebServer server(80);
bool rsStarted = false; uint32_t curBaud = 0; uint8_t curFr = 255;
char devMode = 'n';                    // 'i' biến tần, 'p' đồng hồ, 'n' không đọc
uint32_t lastPoll = 0;
String lastMsg = "San sang";

void preTx() { delay(6); while (rs485.available()) rs485.read(); }   // nghỉ giữa 2 khung + xả rác
// ESP32: nhân 0 chạy riêng việc đọc Modbus (mbTask), nhân 1 chạy web (loop).
// Khoá busMtx: mỗi lúc chỉ một bên dùng đường 485 / đổi cài đặt.
SemaphoreHandle_t busMtx;
struct BusLock {
  bool ok;
  BusLock(uint32_t ms) { ok = xSemaphoreTakeRecursive(busMtx, pdMS_TO_TICKS(ms)) == pdTRUE; }
  ~BusLock() { if (ok) xSemaphoreGiveRecursive(busMtx); }
};
uint32_t cfgGen = 0;                  // tăng mỗi khi đổi cài đặt kết nối -> bỏ kết quả đọc cũ
void mbIdle() { vTaskDelay(1); }      // trong lúc chờ biến tần trả lời: nhường CPU
void sendBusy();                      // khai báo trước, định nghĩa sau sendJson
void openPort(uint32_t baud, uint8_t fr, uint8_t id) {
  if (!rsStarted || baud != curBaud || fr != curFr) {
    if (rsStarted) rs485.end();
    rsBegin(baud, FRAMES[fr]);
    rsStarted = true; curBaud = baud; curFr = fr;
    delay(5);
  }
  while (rs485.available()) rs485.read();   // xả rác còn lại (sau khi dò, đổi baud...)
  node.begin(id, rs485);
  node.preTransmission(preTx);
  node.idle(mbIdle);
}
void useInv() { openPort(cfg.inv.baud, cfg.inv.fr, cfg.inv.id); }
void usePm()  { openPort(cfg.pm.baud,  cfg.pm.fr,  cfg.pm.id); }
const Brand& B() { return BRANDS[cfg.inv.brand]; }

String fcErrText(uint8_t rc);
String rcText(uint8_t rc) {
  switch (rc) {
    case 0x00: return "OK";
    case 0xE2: return "Timeout - kiem tra day A/B, Slave ID, baud, khung truyen";
    case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x51: return fcErrText(rc);
    case 0xE3: return "Sai CRC - nhieu hoac sai khung truyen";
    case 0xE0: return "Tra loi sai Slave ID (trung ID?)";
    case 0x01: return "Loi 01 - function code khong ho tro";
    case 0x02: return "Loi 02 - dia chi khong ton tai";
    case 0x03: return "Loi 03 - gia tri khong hop le";
    case 0x04: return "Loi 04 - thiet bi tu choi (kiem tra nguon lenh)";
    default:   return "Loi 0x" + String(rc, HEX);
  }
}
String num(float v, int d) { return isnan(v) ? String("null") : String(v, d); }
String jstr(const char* s) {           // chuỗi JSON an toàn (bỏ dấu ")
  String r = "\""; for (const char* p = s; *p; p++) if (*p != '"' && *p != '\\') r += *p; return r + "\"";
}

// ---------- Biến tần ----------
struct InvStatus {
  bool ok = false; uint8_t rc = 0; uint32_t err = 0; uint16_t status = 0;
  float fCmd = NAN, fOut = NAN, iOut = NAN, vOut = NAN, vDc = NAN;
  float load = NAN;      // tải motor % (Fuji W23)
  float kwh = NAN, runH = NAN, onH = NAN, starts = NAN;   // Fuji: kwh = W22 công suất motor (kW), W79 giờ chạy motor, M20 giờ cấp điện, W78 số lần khởi động
} inv;
uint8_t slowCnt = 0;     // đọc các số thay đổi chậm mỗi 10 lần
float baseHz = 50.0;     // tần số ứng với 130 % vòng tua = tần số max (Fuji: đọc F03 - giống ngõ FM 10 V; hãng khác: 50 Hz)
uint32_t pktOk = 0, pktCrc = 0, pktTmo = 0, pktOther = 0;   // thống kê chất lượng đường truyền
uint8_t  invFails = 0;                                       // số lần lỗi liên tiếp
void countRc(uint8_t rc) { if (rc == 0) pktOk++; else if (rc == 0xE3) pktCrc++; else if (rc == 0xE2) pktTmo++; else pktOther++; }

// Ghi 1 thanh ghi, thử lại tối đa 3 lần (lệnh dừng không được phép bị mất)
// Yaskawa (MEMOBUS) theo tài liệu chỉ chắc chắn hỗ trợ FC16 (10H) để ghi -> dùng FC16.
// Hãng khác dùng FC06; nếu bị từ chối "lệnh không hỗ trợ" (lỗi 01) thì tự chuyển sang FC16.
uint8_t wr16(uint16_t a, uint16_t v) { node.setTransmitBuffer(0, v); return node.writeMultipleRegisters(a, 1); }
uint8_t wrRetry(uint16_t a, uint16_t v) {
  uint8_t rc = 0xE2;
  bool use16 = (BRANDS[cfg.inv.brand].parKind == 3);
  for (uint8_t k = 0; k < 3; k++) {
    rc = use16 ? wr16(a, v) : node.writeSingleRegister(a, v);
    if (rc == 0x01 && !use16) { use16 = true; rc = wr16(a, v); }
    countRc(rc); if (rc == 0) break; delay(40);
  }
  return rc;
}

float pick(int8_t idx, float div) { return idx < 0 ? NAN : node.getResponseBuffer(idx) / div; }

float readOne(uint16_t a, bool wide, float div, uint8_t& rc) {
  if (a == NA) return NAN;
  rc = node.readHoldingRegisters(a, wide ? 2 : 1);
  if (rc != 0) return NAN;
  if (wide) return (int32_t)(((uint32_t)node.getResponseBuffer(0) << 16) | node.getResponseBuffer(1)) / div;
  return node.getResponseBuffer(0) / div;
}

void pollFcInv();
uint8_t fcXfer(uint8_t adr, uint8_t akCmd, uint16_t pnu, uint16_t ind, uint32_t pweOut, uint16_t ctw, uint16_t ref, uint32_t baud,
               int32_t* val, uint8_t* akOut, uint16_t* stw, uint16_t* mav, String* tx, String* rx);
uint8_t fcSendCtl(); void fcLoadRef(); uint8_t fcParRd(uint16_t p, uint16_t ind, int32_t& v); uint8_t fcParWr(uint16_t p, uint16_t ind, int32_t val);
extern uint16_t fcCtw, fcRef; extern bool fcCtl; extern bool fcJogOk; extern uint32_t fcJogT; extern bool dlJog; extern float fcRefMin, fcRefMax; extern bool fcRefOk;
void pollInvOnce() {
  useInv();
  const Brand& b = B();
  if (b.parKind == 8) { pollFcInv(); return; }   // Danfoss FC protocol
  if (b.indiv) {
    uint8_t rc = 0;
    inv.fOut = readOne(b.aFout, b.wide32, b.divF, rc);
    inv.rc = rc; inv.ok = (rc == 0);
    if (!inv.ok) return;               // không trả lời -> bỏ qua các lần đọc sau (mỗi lần chờ 2 s)
    uint8_t r2;
    inv.fCmd = readOne(b.aFcmd, b.wide32, b.divF, r2);
    inv.iOut = readOne(b.aIout, b.wide32, b.divI, r2);
    inv.vOut = readOne(b.aVout, b.wide32, b.divV, r2);
    inv.vDc  = readOne(b.aVdc,  b.wide32, b.divVdc, r2);
    float e  = readOne(b.aErr,    b.wide32, 1.0, r2);
    float s  = readOne(b.aStatus, false,    1.0, r2);
    inv.err = isnan(e) ? 0 : (uint32_t)e;
    inv.status = isnan(s) ? 0 : (uint16_t)s;
    return;
  }
  uint8_t rc = node.readHoldingRegisters(b.monStart, b.monCount);
  inv.rc = rc; inv.ok = (rc == 0);
  if (!inv.ok) return;
  inv.err    = b.iErr    >= 0 ? node.getResponseBuffer(b.iErr)    : 0;
  inv.status = b.iStatus >= 0 ? node.getResponseBuffer(b.iStatus) : 0;
  inv.fCmd = pick(b.iFcmd, b.divF);  inv.fOut = pick(b.iFout, b.divF);
  inv.iOut = pick(b.iIout, b.divI);  inv.vOut = pick(b.iVout, b.divV);
  inv.vDc  = pick(b.iVdc,  b.divVdc);
}

void pollInvCore();
void pollInv() {
  uint32_t gen = cfgGen;
  pollInvCore();
  if (gen != cfgGen) { inv = InvStatus(); invFails = 0; lastPoll = 0; }   // vừa đổi ID / hãng trong lúc đọc -> bỏ kết quả, đọc lại ngay
}
void pollInvCore() {
  if (dlJog && (B().parKind == 1 || B().parKind == 7 || B().parKind == 9 || B().parKind == 10) && devMode == 'i' && millis() - fcJogT > 1200) {   // Delta jog: thả nút / mất tín hiệu -> dừng
    useInv(); wrRetry(B().regCmd, B().cmdStop); dlJog = false; lastMsg = "Jog: tha nut / mat ket noi -> DUNG";
  }
  InvStatus prev = inv;
  pollInvOnce();
  if (!inv.ok && inv.rc != 0xE2) { delay(30); pollInvOnce(); }   // lỗi CRC / sai ID: đọc lại ngay 1 lần
  countRc(inv.rc);
  if (inv.ok) {
    invFails = 0;
    if (B().parKind == 2) {                 // Fuji: W23 tải motor (%) theo định mức motor, số có dấu, 1 %
      delay(5);
      uint8_t r = node.readHoldingRegisters(0x0F17, 1); countRc(r);
      inv.load = (r == 0) ? (float)(int16_t)node.getResponseBuffer(0) : (isnan(prev.load) ? NAN : prev.load);
      delay(5);   // W22 công suất ra motor (kW), data format [24]: bit15-14 mũ, bit13-0 định trị, giá trị = định trị x 10^(mũ-2)
      r = node.readHoldingRegisters(0x0F16, 1); countRc(r);
      if (r == 0) { uint16_t v = node.getResponseBuffer(0); inv.kwh = (v & 0x3FFF) * pow(10, (int)(v >> 14) - 2); }
      else inv.kwh = prev.kwh;
      if (slowCnt++ % 10 == 0) {
        auto rd1 = [](uint16_t a, bool& ok) -> uint16_t { delay(5); uint8_t r = node.readHoldingRegisters(a, 1); countRc(r); ok = (r == 0); return ok ? node.getResponseBuffer(0) : 0; };
        bool ok; uint16_t v;
        v = rd1(0x0F4F, ok); inv.runH = ok ? v * 10.0f : NAN;    // W79 giờ chạy motor, format [74]: đơn vị 10 h
        if (!ok) { v = rd1(0x045E, ok); inv.runH = ok ? v * 10.0f : NAN; }   // Ace không có W79 -> H94 giờ chạy motor 1 (đơn vị 10 h)
        v = rd1(0x0814, ok); inv.onH = ok ? (float)v : NAN;      // M20 giờ vận hành (cấp điện) của biến tần, h
        v = rd1(0x0F4E, ok); inv.starts = ok ? (float)v : NAN;   // W78 số lần khởi động
        v = rd1(0x0003, ok); if (ok && v >= 100) baseHz = v / 10.0;   // F03 tần số max (558 = 55.8 Hz)
      } else { inv.runH = prev.runH; inv.onH = prev.onH; inv.starts = prev.starts; }
    } else if (B().parKind != 8) { inv.load = inv.kwh = inv.runH = inv.onH = inv.starts = NAN; baseHz = 50.0; }
    else { if (isnan(inv.load)) inv.load = prev.load; if (isnan(inv.kwh)) inv.kwh = prev.kwh; }
    return;
  }
  invFails++;
  if (invFails < 3 && prev.ok) {         // lỗi thoáng qua: giữ số liệu cũ, chưa báo mất kết nối
    uint8_t rc = inv.rc; inv = prev; inv.rc = rc; inv.ok = true;
  }
}

// ---- Danfoss FC profile (control word coil 1-16, bus reference coil 17-32) ----
// bit2 DC brake, bit3 coast, bit4 quick stop, bit5 hold (1 = không tác động),
// bit6 1 = chạy, bit7 reset, bit10 dữ liệu hợp lệ, bit15 đảo chiều -> ĐỐI CHIẾU manual
const uint16_t DAN_STOP = 0x043C, DAN_FWD = 0x047C, DAN_REV = 0x847C, DAN_RESET = 0x04BC;
const float    DANFOSS_FMAX = 50.0;    // = thông số 202
uint16_t danCtw = DAN_STOP, danRef = 0;
uint8_t danfossWrite1();
uint8_t danfossWrite() {
  uint8_t rc = 0xE2;
  for (uint8_t k = 0; k < 3; k++) { rc = danfossWrite1(); countRc(rc); if (rc == 0) break; delay(40); }
  return rc;
}
uint8_t danfossWrite1() {
  node.setTransmitBuffer(0, danCtw);
  node.setTransmitBuffer(1, danRef);
  return node.writeMultipleCoils(0, 32);
}

bool blockedRO() {
  if (!cfg.inv.ro) return false;
  lastMsg = "Dang CHI DOC - bo tick 'Chi doc' trong Ket noi neu muon dieu khien/ghi";
  return true;
}

void invCmd(const String& c) {
  if (blockedRO()) return;
  useInv();
  const Brand& b = B();
  uint8_t rc = 0xFF;
  if (b.parKind == 8) {                           // Danfoss FC protocol
    if      (c == "fwd")  fcCtw = 0x047C;
    else if (c == "rev")  fcCtw = 0x847C;
    else if (c == "stop") fcCtw = 0x043C;
    else if (c == "jog" || c == "jogr") {      // an toàn: kiểm tra tần số jog (213, x0.1 Hz) trước khi chạy
      int32_t j = 0; uint8_t r = (fcJogOk && (fcCtw & 0x0100)) ? 0 : fcParRd(213, 0, j);
      if (fcJogOk && (fcCtw & 0x0100)) { fcJogT = millis(); return; }   // đang jog: chỉ gia hạn, không đọc lại 213
      if (r != 0 || j > 600) {
        lastMsg = r != 0 ? "Jog: khong doc duoc 213, khong chay" : "TU CHOI Jog: 213 = " + String(j / 10.0, 1) + " Hz qua cao (bien tan se chay toi gioi han 202). Sua 213 truoc";
        LOG.println(lastMsg); return;
      }
      fcCtw = (c == "jogr") ? 0x857C : 0x057C;    // bit 8 jog, bit 15 đảo chiều
      fcJogOk = true; fcJogT = millis();
    }
    else if (c == "coast") fcCtw = 0x0434;
    if (c == "reset") { fcCtw = 0x04BC; fcCtl = true; rc = fcSendCtl(); delay(60); fcCtw = 0x043C; fcSendCtl(); }
    else if (c == "fwd" || c == "rev" || c == "stop" || c == "jog" || c == "jogr" || c == "coast") { fcCtl = true; rc = fcSendCtl(); }
    if (c != "jog" && c != "jogr") fcJogOk = false;
    lastMsg = c + ": " + (rc == 0xFF ? String("khong ho tro") : rcText(rc));
    LOG.println(lastMsg);
    return;
  }
  if ((b.parKind == 1 || b.parKind == 7 || b.parKind == 9 || b.parKind == 10) && (c == "jog" || c == "jogr")) {
    // Toshiba: FA00 bit8 jog + bit10 chạy (+ bit9 nghịch), tần số jog F260 (0260H, 0.01 Hz)
    // Delta VFD-M: 2000H bit0-1 = 11 (jog + run), bit4-5 = 01 thuận / 10 nghịch; jog Pr.16
    // PowerFlex 4/40: 2000h bit2 = jog, bit4-5 = 01 thuận / 10 nghịch; jog A078 (22B-UM001 phụ lục C)
    bool p5 = b.parKind == 10, pf = b.parKind == 7 || p5, ts = b.parKind == 9;   // PF525: jog A431 (0.01 Hz), lệnh như PF40
    uint16_t jp = ts ? 0x0260 : (p5 ? 431 : (pf ? 78 : 16)); const char* jn = ts ? "F260" : (p5 ? "A431" : (pf ? "A078" : "Pr.16"));
    float js = (ts || p5) ? 100.0 : 10.0;
    if (dlJog) { fcJogT = millis(); return; }                 // đang jog: chỉ gia hạn
    delay(5); uint8_t r = node.readHoldingRegisters(jp, 1);    // tần số jog, đơn vị 0.1 Hz
    uint16_t j = r == 0 ? node.getResponseBuffer(0) : 0; countRc(r);
    if (r != 0 || j / js > 60.0) {
      lastMsg = r != 0 ? String("Jog: khong doc duoc ") + jn + ", khong chay" : String("TU CHOI Jog: ") + jn + " = " + String(j / js, 1) + " Hz qua cao. Sua truoc";
      LOG.println(lastMsg); return;
    }
    rc = wrRetry(b.regCmd, ts ? (c == "jogr" ? 0xC700 : 0xC500) : pf ? (c == "jogr" ? 0x0024 : 0x0014) : (c == "jogr" ? 0x0023 : 0x0013));
    dlJog = (rc == 0); fcJogT = millis();
    lastMsg = String(c == "jogr" ? "Jog nghich" : "Jog thuan") + " (" + jn + " = " + String(j / js, 1) + " Hz): " + rcText(rc);
    LOG.println(lastMsg); return;
  }
  if (b.parKind == 1 || b.parKind == 7 || b.parKind == 9 || b.parKind == 10) dlJog = false;
  if (b.coilCtl) {
    if      (c == "fwd")  { danCtw = DAN_FWD;  rc = danfossWrite(); }
    else if (c == "rev")  { danCtw = DAN_REV;  rc = danfossWrite(); }
    else if (c == "stop") { danCtw = DAN_STOP; rc = danfossWrite(); }
    else if (c == "reset") { danCtw = DAN_RESET; rc = danfossWrite(); delay(50); danCtw = DAN_STOP; danfossWrite(); }
  } else if (b.regCmd != NA) {
    if      (c == "fwd")  rc = wrRetry(b.regCmd, b.cmdFwd);
    else if (c == "rev")  rc = wrRetry(b.regCmd, b.cmdRev);
    else if (c == "stop") rc = wrRetry(b.regCmd, b.cmdStop);
    else if (c == "reset") {
      rc = wrRetry(b.regReset, b.valReset);
      if (rc == 0 && b.resetRelease) { delay(50); wrRetry(b.regReset, 0); }
    }
  }
  lastMsg = c + ": " + (rc == 0xFF ? String("khong ho tro") : rcText(rc));
  LOG.println(lastMsg);
}

void invFreq(float hz) {
  if (blockedRO()) return;
  useInv();
  if (hz < 0) hz = 0;
  if (hz > FREQ_MAX_HZ) hz = FREQ_MAX_HZ;
  uint8_t rc;
  if (B().parKind == 8) {                         // Danfoss FC: Hz -> % giữa 204 (min) và 205 (max)
    if (!fcRefOk) fcLoadRef();
    float pct = (hz - fcRefMin) / (fcRefMax - fcRefMin); if (pct < 0) pct = 0; if (pct > 1) pct = 1;
    fcRef = (uint16_t)(pct * 16384.0f + 0.5f);
    if (!fcCtl) { fcCtw = 0x043C; fcCtl = true; }   // chưa có lệnh chạy: gửi kèm lệnh dừng (không tự chạy)
    rc = fcSendCtl();
    lastMsg = "Dat " + String(hz, 2) + " Hz (" + String(pct * 100, 1) + " % cua " + String(fcRefMin, 1) + "-" + String(fcRefMax, 1) + " Hz): " + rcText(rc);
    LOG.println(lastMsg);
    return;
  }
  if (B().coilCtl) {
    float pct = hz / DANFOSS_FMAX; if (pct > 1) pct = 1;
    danRef = (uint16_t)(pct * 16384.0 + 0.5);
    rc = danfossWrite();
  } else if (B().regFreq != NA) {
    rc = wrRetry(B().regFreq, (uint16_t)(hz * B().freqMul + 0.5));
  } else { lastMsg = "Hang nay chua ho tro dat tan so"; return; }
  lastMsg = "Dat " + String(hz, 2) + " Hz: " + rcText(rc);
  LOG.println(lastMsg);
}

// ---------- Đồng hồ điện (float32 = 2 thanh ghi, word cao trước) ----------
// Số thanh ghi theo tài liệu Schneider. Cài đặt đồng hồ: cfg.pm.brand = số model,
// cfg.pm.ro = 1 nghĩa là "trừ 1" khi gửi (cách đánh số thường gặp của Schneider).
const Meter& M() { return METERS[cfg.pm.brand < METER_COUNT ? cfg.pm.brand : 0]; }

struct PmStatus {
  bool ok = false; uint8_t rc = 0;
  float i1 = NAN, i2 = NAN, i3 = NAN, iAvg = NAN, v12 = NAN, v23 = NAN, v31 = NAN, vllAvg = NAN;
  float v1n = NAN, v2n = NAN, v3n = NAN, vlnAvg = NAN, pKw = NAN, hz = NAN, pf = NAN, kwh = NAN;
  float pa = NAN, pb = NAN, pc = NAN;
} pm;
// cfg.pm.ro: bit0 = trừ 1 khi gửi, bit1 = đảo thứ tự 2 word của số float
float f32(uint8_t i) {
  uint16_t a = node.getResponseBuffer(i), b = node.getResponseBuffer(i + 1);
  uint32_t raw = (cfg.pm.ro & 2) ? ((uint32_t)b << 16) | a : ((uint32_t)a << 16) | b;
  float f; memcpy(&f, &raw, 4); return f;
}
uint8_t pmRead(uint16_t reg, uint8_t n) {
  uint16_t a = (cfg.pm.ro & 1) ? reg - 1 : reg;
  return M().fc04 ? node.readInputRegisters(a, n) : node.readHoldingRegisters(a, n);
}
float pmF(uint16_t reg) { if (reg == NA) return NAN; return pmRead(reg, 2) == 0 ? f32(0) : NAN; }
// INT64 Wh (4 thanh ghi, word cao trước) -> kWh. 0x8000000000000000 = không có dữ liệu
float pmI64kWh(uint16_t reg) {
  if (reg == NA || pmRead(reg, 4) != 0) return NAN;
  uint64_t v = 0; for (uint8_t i = 0; i < 4; i++) v = (v << 16) | node.getResponseBuffer(i);
  if (v == 0x8000000000000000ULL) return NAN;
  return (float)((double)(int64_t)v / 1000.0);
}
void pollPm() {
  usePm();
  const Meter& m = M();
  uint8_t rc = pmRead(m.hz, 2);        // tần số trước: kiểm tra kết nối + số dễ đối chiếu (~50 Hz)
  pm.rc = rc; pm.ok = (rc == 0);
  if (!pm.ok) return;
  pm.hz = f32(0);
  pm.vlnAvg = pmF(m.vln); pm.vllAvg = pmF(m.vll); pm.iAvg = pmF(m.ia);
  pm.pKw = pmF(m.kw);     pm.pf = pmF(m.pf);
  pm.kwh = m.kwhType == 1 ? pmI64kWh(m.kwh) : pmF(m.kwh);
  pm.pa = pmF(m.pa); pm.pb = pmF(m.pb); pm.pc = pmF(m.pc);
  pm.i1 = pmF(m.i1);   pm.i2 = pmF(m.i2);   pm.i3 = pmF(m.i3);
  pm.v12 = pmF(m.v12); pm.v23 = pmF(m.v23); pm.v31 = pmF(m.v31);
  pm.v1n = pmF(m.v1n); pm.v2n = pmF(m.v2n); pm.v3n = pmF(m.v3n);
}

// =====================================================================
//  DÒ TÌM THIẾT BỊ (gửi khung thô, chờ ngắn, không dùng ModbusMaster)
// =====================================================================
uint16_t crc16(const uint8_t* d, uint8_t n) {
  uint16_t c = 0xFFFF;
  for (uint8_t i = 0; i < n; i++) { c ^= d[i]; for (uint8_t b = 0; b < 8; b++) c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1; }
  return c;
}
const uint32_t SCAN_BAUDS[] = {2400, 4800, 9600, 19200, 38400};
struct Scan {
  bool on = false; uint8_t bMask = 0, fMask = 0, idFrom = 1, idTo = 32;
  uint8_t bi = 0, fi = 0, id = 1; uint16_t done = 0, total = 0;
  String found = "";                   // JSON các thiết bị tìm thấy
  uint8_t nFound = 0;
  bool stopOnFind = true;              // dừng ngay khi tìm thấy thiết bị đầu tiên
} sc;

// Gửi 1 khung FC03 thô, chờ trả lời. Trả về: 0 = trả lời bình thường, 1 = trả lời báo lỗi (exception),
// 2 = không trả lời / sai CRC. tx, rx: chuỗi hex để hiển thị kiểm tra.
uint8_t rawRead(uint8_t id, uint16_t addr, uint16_t cnt, uint32_t baud, String* tx, String* rx, uint8_t* excCode) {
  uint8_t f[8] = { id, 0x03, (uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)(cnt >> 8), (uint8_t)cnt, 0, 0 };
  uint16_t c = crc16(f, 6); f[6] = c & 0xFF; f[7] = c >> 8;
  while (rs485.available()) rs485.read();
  rs485.write(f, 8);
  uint8_t r[80]; uint8_t n = 0;
  uint32_t wait = 80 + 40000UL / baud * 10 + cnt * 2;   // ms
  uint32_t t0 = millis(), lastByte = millis();
  while (millis() - t0 < wait) {
    while (rs485.available() && n < sizeof(r)) { r[n++] = rs485.read(); lastByte = millis(); }
    if (n >= 5 && millis() - lastByte > 8) break;
    vTaskDelay(1);
  }
  auto hx = [](const uint8_t* d, uint8_t k) { String h; char b[4]; for (uint8_t i = 0; i < k; i++) { sprintf(b, "%02X ", d[i]); h += b; } h.trim(); return h; };
  if (tx) *tx = hx(f, 8);
  if (rx) *rx = n ? hx(r, n) : String("(khong co byte nao)");
  if (n < 5 || r[0] != id) return 2;
  uint8_t len = (r[1] & 0x80) ? 5 : (r[1] == 0x03 ? 5 + r[2] : 0);
  if (!len || n < len) return 2;
  uint16_t rc = crc16(r, len - 2);
  if (!(r[len - 2] == (rc & 0xFF) && r[len - 1] == (rc >> 8))) return 2;
  if (r[1] & 0x80) { if (excCode) *excCode = r[2]; return 1; }
  return 0;
}

// =====================================================================
//  DANFOSS FC PROTOCOL (VLT 2800 / 5000 / FCD 300 đời cũ) - CHỈ ĐỌC
//  Khung ký tự: 8 bit, CHẴN (even), 1 stop = 8E1. Mặc định 9600.
//  Khung dài 16 byte: STX(02) LGE(0E) ADR PKE(2) IND(2) PWEh(2) PWEl(2) PCD1(2) PCD2(2) BCC
//  BCC = XOR mọi byte từ STX tới hết PCD2.  PKE = AK(4 bit) + số thông số (11 bit), AK 1 = đọc.
//  ADR: kiểu Danfoss = 0x80 + ID (1-126); kiểu USS/Profidrive = ID (1-31). Tool thử cả hai.
//  PCD1 (control word) = 0000 -> bit 10 = 0 "dữ liệu không hợp lệ": biến tần BỎ QUA, không chạy/dừng.
//  Ví dụ trong tài liệu Danfoss: đọc 520 ở ID 2 = 02 0E 82 12 08 00 00 00 00 00 00 00 00 00 00 94
// =====================================================================
// Trả về 0 = đọc được (AK 1/2), 1 = biến tần trả lời báo lỗi (AK 7, mã lỗi trong *val), 2 = không trả lời / sai
// fcXfer: gửi 1 khung dài. ak = lệnh (1 đọc, 0xE ghi word RAM+EEPROM, 0xD ghi double word RAM+EEPROM, 0 = không lệnh thông số)
//        ctw/ref = control word + tần số đặt (PCD1/PCD2). ctw = 0 -> bit 10 = 0 -> biến tần bỏ qua.
uint8_t fcXfer(uint8_t adr, uint8_t akCmd, uint16_t pnu, uint16_t ind, uint32_t pweOut, uint16_t ctw, uint16_t ref, uint32_t baud,
               int32_t* val, uint8_t* akOut, uint16_t* stw, uint16_t* mav, String* tx, String* rx) {
  openPort(baud, 2, 1);                         // 2 = 8E1
  uint8_t f[16] = { 0x02, 0x0E, adr, (uint8_t)((akCmd << 4) | ((pnu >> 8) & 0x07)), (uint8_t)pnu,
                    (uint8_t)(ind >> 8), (uint8_t)ind,
                    (uint8_t)(pweOut >> 24), (uint8_t)(pweOut >> 16), (uint8_t)(pweOut >> 8), (uint8_t)pweOut,
                    (uint8_t)(ctw >> 8), (uint8_t)ctw, (uint8_t)(ref >> 8), (uint8_t)ref, 0 };
  uint8_t x = 0; for (uint8_t i = 0; i < 15; i++) x ^= f[i]; f[15] = x;
  delay(5); while (rs485.available()) rs485.read();
  rs485.write(f, 16);
  uint8_t r[40]; uint8_t n = 0;
  uint32_t t0 = millis(), lastByte = millis();
  while (millis() - t0 < 200) {
    while (rs485.available() && n < sizeof(r)) { r[n++] = rs485.read(); lastByte = millis(); }
    if (n >= 16 && millis() - lastByte > 6) break;
    yield();
  }
  auto hxs = [](const uint8_t* d, uint8_t k) { String h; char b[4]; for (uint8_t i = 0; i < k; i++) { sprintf(b, "%02X ", d[i]); h += b; } h.trim(); return h; };
  if (tx) *tx = hxs(f, 16);
  if (rx) *rx = n ? hxs(r, n) : String("(khong co byte nao)");
  // tìm STX trong dữ liệu nhận (bỏ byte rác phía trước nếu có)
  uint8_t s = 0; while (s < n && r[s] != 0x02) s++;
  if (n - s < 8) { countRc(0xE2); return 2; }
  uint8_t lge = r[s + 1], tot = lge + 2;
  if (lge < 6 || s + tot > n) { countRc(0xE2); return 2; }
  uint8_t c = 0; for (uint8_t i = 0; i < tot - 1; i++) c ^= r[s + i];
  if (c != r[s + tot - 1]) { countRc(0xE3); return 2; }    // sai BCC
  if ((r[s + 2] & 0x7F) != (adr & 0x7F)) { countRc(0xE2); return 2; }
  countRc(0);
  const uint8_t* d = r + s + 3;
  if (lge == 0x0E) {
    uint16_t pke = (d[0] << 8) | d[1];
    uint8_t ak = pke >> 12; if (akOut) *akOut = ak;
    uint32_t pwe = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | ((uint32_t)d[6] << 8) | d[7];
    if (stw) *stw = (d[8] << 8) | d[9];
    if (mav) *mav = (d[10] << 8) | d[11];
    // AK 7 = lỗi: VLT 2800 trả số thông số nguyên trong PKE, mã lỗi nằm trong PWE
    if (ak == 7) { if (val) *val = ((pke & 0x07FF) == (pnu & 0x07FF)) ? (int32_t)(pwe & 0xFFFF) : (int32_t)(pke & 0x07FF); return 1; }
    if (val) *val = (int32_t)pwe;               // lấy đủ 32 bit (VLT 2800 trả AK=1 cả với số 32 bit, vd 601)
    return 0;
  }
  if (lge == 0x06) { if (stw) *stw = (d[0] << 8) | d[1]; if (mav) *mav = (d[2] << 8) | d[3]; if (akOut) *akOut = 0; return 1; }
  return 2;
}

uint8_t fcRead(uint8_t adr, uint16_t pnu, uint16_t ind, uint32_t baud, int32_t* val, uint8_t* akOut,
               uint16_t* stw, uint16_t* mav, String* tx, String* rx) {
  return fcXfer(adr, 1, pnu, ind, 0, 0, 0, baud, val, akOut, stw, mav, tx, rx);
}

// ---------- Điều khiển Danfoss FC (control word theo FC profile, tài liệu Danfoss VLT) ----------
//  047C = chạy thuận · 847C = chạy nghịch (bit 15, cần 506 cho phép) · 043C = dừng theo ramp
//  04BC = dừng + reset (bit 7) · 057C = chạy jog (bit 8, tần số = 213)   -- bit 10 = 1 "dữ liệu hợp lệ"
//  Tần số đặt (PCD2): 4000h = 100 % = tham chiếu max (205), 0 = tham chiếu min (204) khi 203 = min-max
uint16_t fcCtw = 0x043C, fcRef = 0; bool fcCtl = false;          // fcCtl = đã nhận điều khiển từ tool
bool fcJogOk = false; uint32_t fcJogT = 0;
bool dlJog = false;                                                // Delta: đang jog (2000H = 0013h / 0023h)                         // jog: phải giữ nút (web gửi lại mỗi 0,4 s), mất tín hiệu 1,2 s -> dừng
float fcRefMin = 0, fcRefMax = 50; bool fcRefOk = false;
uint8_t fcAdr() { return 0x80 | (cfg.inv.id & 0x7F); }
// gửi control word hiện tại (thử lại 3 lần - lệnh dừng không được mất). Trả về 0 nếu biến tần trả lời
uint8_t fcSendCtl() {
  uint8_t r = 2;
  for (uint8_t k = 0; k < 3 && r == 2; k++) {
    int32_t v; uint8_t ak; uint16_t st, mv;
    r = fcXfer(fcAdr(), 1, 534, 0, 0, fcCtw, fcRef, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr);
    if (r == 2) delay(30);
  }
  return r == 2 ? 0xE2 : 0;
}
void fcLoadRef() {                       // đọc 204 / 205 (index -3, Hz) để đổi Hz -> % tham chiếu
  int32_t v; uint8_t ak; uint16_t st, mv;
  bool a = fcRead(fcAdr(), 204, 0, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr) == 0; if (a) fcRefMin = v / 1000.0f;
  delay(3);
  bool b = fcRead(fcAdr(), 205, 0, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr) == 0; if (b) fcRefMax = v / 1000.0f;
  fcRefOk = a && b && fcRefMax > fcRefMin;
}
// đọc/ghi 1 thông số (dùng cho ô đọc/ghi theo mã và sao lưu). rc: 0 = OK, 0xE2 = không trả lời, khác = mã lỗi biến tần + 0x40
uint8_t fcParRd(uint16_t p, uint16_t ind, int32_t& v) {
  uint8_t ak; uint16_t st, mv;
  uint8_t r = fcRead(fcAdr(), p, ind, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr);
  if (r == 2) { delay(20); r = fcRead(fcAdr(), p, ind, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr); }
  return r == 0 ? 0 : (r == 1 ? (uint8_t)(0x40 + (v & 0x3F)) : 0xE2);
}
uint8_t fcParWr(uint16_t p, uint16_t ind, int32_t val) {
  int32_t v = 0; uint8_t ak; uint16_t st, mv;
  uint8_t r = fcXfer(fcAdr(), 0xE, p, ind, (uint32_t)val, 0, 0, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr);  // ghi word
  if (r == 1 && v == 5)                                                                                                // sai kiểu -> ghi double word
    r = fcXfer(fcAdr(), 0xD, p, ind, (uint32_t)val, 0, 0, cfg.inv.baud, &v, &ak, &st, &mv, nullptr, nullptr);
  return r == 0 ? 0 : (r == 1 ? (uint8_t)(0x40 + (v & 0x3F)) : 0xE2);
}
String fcErrText(uint8_t rc) {
  switch (rc) {
    case 0x40: return "Danfoss: khong co thong so nay";
    case 0x41: return "Danfoss: khong cho ghi (chi doc / dang khoa 018)";
    case 0x42: return "Danfoss: gia tri ngoai gioi han";
    case 0x43: return "Danfoss: sai index";
    case 0x45: return "Danfoss: sai kieu du lieu";
    case 0x51: return "Danfoss: khong doi duoc luc nay (dung bien tan truoc)";
  }
  return "Danfoss: loi " + String(rc - 0x40);
}

// Trang Biến tần với hãng "Danfoss VLT 2800 FC protocol (doi cu)": đọc các thông số giám sát bằng FC
void pollFcInv() {
  uint8_t adr = 0x80 | (cfg.inv.id & 0x7F);          // địa chỉ kiểu Danfoss (đã chạy thực tế)
  uint8_t ak; uint16_t stw = 0, mav = 0;
  auto rd = [&](uint16_t p, int32_t& out) -> bool { delay(3); return fcRead(adr, p, 0, cfg.inv.baud, &out, &ak, &stw, &mav, nullptr, nullptr) == 0; };
  int32_t x = 0;
  // khung đầu mang luôn control word (nếu đang điều khiển từ tool) để biến tần giữ lệnh chạy / tần số
  if ((fcCtw & 0x0100) && fcCtl && millis() - fcJogT > 1200) { fcCtw = 0x043C; fcJogOk = false; fcSendCtl(); lastMsg = "Jog: tha nut / mat ket noi -> DUNG"; }
  bool sc2 = fcCtl && devMode == 'i';               // chỉ gửi lệnh ở trang Biến tần (trang 2 máy chỉ đọc)
  uint8_t r0 = fcXfer(adr, 1, 518, 0, 0, sc2 ? fcCtw : 0, sc2 ? fcRef : 0, cfg.inv.baud, &x, &ak, &stw, &mav, nullptr, nullptr);
  if (r0 != 0) { inv.ok = false; inv.rc = 0xE2; return; }
  inv.ok = true; inv.rc = 0;
  inv.fOut = (int16_t)(x & 0xFFFF) / 10.0f;        // 518 tần số, index -1, số có dấu
  inv.fCmd = rd(516, x) ? x / 1000.0f : NAN;        // 516 tham chiếu [đơn vị] (Hz), index -3
  if (!fcRefOk || slowCnt++ % 20 == 0) fcLoadRef();
  inv.iOut = rd(520, x) ? x / 100.0f : NAN;         // 520 dòng motor, index -2
  inv.vOut = rd(524, x) ? x / 10.0f  : NAN;         // 524 áp motor, index -1
  inv.vDc  = rd(525, x) ? (float)x   : NAN;         // 525 áp DC, index 0
  inv.status = rd(534, x) ? (uint16_t)x : 0;        // 534 status word
  inv.kwh  = rd(522, x) ? x / 100.0f : NAN;         // 522 công suất, index 1 (x10 W) -> kW = thô / 100 (CHƯA đối chiếu màn hình)
  static float ratedA = 0; static uint8_t rk = 0;   // 105 dòng định mức motor, index -2 (đọc lại mỗi 30 lượt)
  if (ratedA <= 0 || rk++ % 30 == 0) { if (rd(105, x) && x > 0) ratedA = x / 100.0f; }
  inv.load = (ratedA > 0 && !isnan(inv.iOut)) ? inv.iOut * 100.0f / ratedA : NAN;   // tải theo dòng: dòng ra / dòng định mức motor
  inv.runH = inv.onH = inv.starts = NAN;
  inv.err    = rd(538, x) ? (uint32_t)x : 0;        // 538 alarm word (bit)
}

// Sau khi tìm thấy: thử thanh ghi giám sát của từng hãng -> hãng nào đọc được thì gợi ý
String identifyBrands(uint8_t id, uint32_t baud) {
  String j = "";
  uint8_t nb = sizeof(BRANDS) / sizeof(BRANDS[0]);
  for (uint8_t i = 0; i < nb; i++) {
    const Brand& b = BRANDS[i];
    uint16_t a = b.indiv ? b.aFout : b.monStart;
    uint16_t c = b.indiv ? (b.wide32 ? 2 : 1) : b.monCount;
    if (a == NA || b.parKind == 8) continue;
    if (rawRead(id, a, c, baud, nullptr, nullptr, nullptr) == 0) { if (j.length()) j += ","; j += String(i); }
    delay(20);
  }
  return j;
}

bool nextCombo() {                     // nhảy sang baud/khung kế tiếp có tick
  while (true) {
    sc.fi++;
    if (sc.fi > 3) { sc.fi = 0; sc.bi++; }
    if (sc.bi > 4) return false;
    if ((sc.bMask >> sc.bi & 1) && (sc.fMask >> sc.fi & 1)) return true;
  }
}
bool firstCombo() {
  sc.bi = 0; sc.fi = 0;
  if ((sc.bMask & 1) && (sc.fMask & 1)) return true;
  return nextCombo();
}

void scanStep() {
  if (!sc.on) return;
  uint32_t baud = SCAN_BAUDS[sc.bi];
  if (!rsStarted || baud != curBaud || sc.fi != curFr) {
    if (rsStarted) rs485.end();
    rsBegin(baud, FRAMES[sc.fi]);
    rsStarted = true; curBaud = baud; curFr = sc.fi; delay(10);
  }
  uint8_t r = rawRead(sc.id, 0x0000, 1, baud, nullptr, nullptr, nullptr);
  if (r != 2) {
    String br = identifyBrands(sc.id, baud);
    if (sc.nFound) sc.found += ",";
    sc.found += "{\"id\":" + String(sc.id) + ",\"baud\":" + String(baud) + ",\"fr\":" + String(sc.fi) +
                ",\"exc\":" + String(r == 1 ? 1 : 0) + ",\"brands\":[" + br + "]}";
    sc.nFound++;
    LOG.printf("Tim thay ID %u @ %lu khung %u, hang doc duoc: [%s]\n", sc.id, (unsigned long)baud, sc.fi, br.c_str());
    if (sc.stopOnFind) {
      sc.done++; sc.on = false; curBaud = 0;     // buộc mở lại cổng khi kết nối
      lastMsg = "Da tim thay, dung do";
      return;
    }
  }
  sc.done++;
  if (sc.id >= sc.idTo) {
    sc.id = sc.idFrom;
    if (!nextCombo()) { sc.on = false; curBaud = 0; lastMsg = "Do xong"; }
  } else sc.id++;
}


// =====================================================================
//  SAO LƯU / SO SÁNH / KHÔI PHỤC THÔNG SỐ
//  - Sao lưu: đọc lần lượt dải thông số của hãng, giữ lại địa chỉ đọc được -> file CSV
//  - So sánh: đọc lại biến tần, liệt kê thông số khác bản sao lưu
//  - Khôi phục: chỉ ghi thông số KHÁC, BỎ QUA thông số truyền thông và lệnh reset nhà máy
//  File lưu ở /bk/<tên>.csv (LittleFS), tải về / tải lên qua trang web
// =====================================================================
bool fsOk = false;
const uint16_t BK_MAX = 1600;
uint16_t bkAddr[BK_MAX];
int32_t  bkVal[BK_MAX];
uint16_t bkN = 0;
uint8_t  bkBrand = 255;

struct Job {
  uint8_t type = 0;                    // 1 sao lưu, 2 so sánh, 3 khôi phục
  bool on = false;
  uint16_t i = 0, total = 0, ok = 0, diff = 0, fail = 0, skip = 0, same = 0, toRow = 0;
  String name = "", msg = "", diffs = "";
  uint8_t nd = 0;
  bool full = false;                   // khôi phục toàn bộ: ghi cả thông số truyền thông / khoá ở cuối
  uint16_t defI[48]; uint8_t nDef = 0, dPhase = 0, dPos = 0;   // các thông số để ghi sau cùng
} job;

String codeLabel(uint8_t k, uint16_t a) {
  char b[16];
  switch (k) {
    case 1: snprintf(b, sizeof(b), "P%02u", a); break;
    case 2: { const char* G = "FECPHAoSM?r??JyWXZbd"; uint8_t g = a >> 8;
              snprintf(b, sizeof(b), "%c%02u", g < 20 ? G[g] : '?', a & 0xFF); } break;
    case 3: snprintf(b, sizeof(b), "%04XH", a); break;
    case 4: snprintf(b, sizeof(b), "Pr.%u", a >= 4999 ? a - 3999 : a - 999); break;
    case 5: snprintf(b, sizeof(b), "%u", (a + 1) / 10); break;
    case 6: { uint16_t pn = (a + 1) / 10; snprintf(b, sizeof(b), "%u-%02u", pn / 100, pn % 100); } break;
    case 7: snprintf(b, sizeof(b), "%c%03u", a <= 30 ? 'd' : (a <= 46 ? 'P' : 'A'), a); break;   // PowerFlex 4/40: P031..P046, A tu 047
    case 10: snprintf(b, sizeof(b), "%c%03u", a < 30 ? 'b' : a < 62 ? 'P' : a <= 106 ? 't' : a <= 175 ? 'C' : a <= 214 ? 'L' : a <= 394 ? 'd' : a <= 589 ? 'A' : 'F', a); break;   // PowerFlex 525
    case 9: if (a >= 0x100) snprintf(b, sizeof(b), "F%03X", a); else snprintf(b, sizeof(b), "%04X", a); break;   // Toshiba
    default: snprintf(b, sizeof(b), "%u", a);
  }
  return String(b);
}

void addRange(uint32_t from, uint32_t to) { for (uint32_t a = from; a <= to && bkN < BK_MAX; a++) bkAddr[bkN++] = a; }

// Dải thông số cần đọc khi sao lưu, theo từng hãng
void buildCandidates(uint8_t k) {
  bkN = 0;
  switch (k) {
    case 1: addRange(0, 157); break;                                   // Delta VFD-M P00..P157
    case 2: { const uint8_t g[] = {0, 1, 2, 3, 4, 5, 0x0D, 0x13, 6};   // Fuji F E C P H A J d o (không đọc y)
              for (uint8_t x : g) addRange(((uint32_t)x << 8), ((uint32_t)x << 8) | 99); } break;
    case 3: addRange(0x0100, 0x05FF); break;                           // Yaskawa: vùng thông số A..o
    case 4: addRange(999, 999 + 899); addRange(3999 + 1000, 3999 + 1359); break;   // Mitsubishi Pr.0..899 + Pr.1000..1359 (800: 44000+Pr). Bỏ Pr.9xx (997 tạo lỗi, 998/999 tự cài đặt)
    case 5: for (uint16_t p = 1; p <= 499 && bkN < BK_MAX; p++) bkAddr[bkN++] = p * 10 - 1; break; // VLT 2800 001..499
    case 6: { const uint8_t g[] = {0, 1, 2, 3, 4, 5, 6, 7, 13, 14, 22, 30};                         // FC: không đọc 8-**, 15/16-**
              for (uint8_t x : g) for (uint16_t y = 0; y < 100 && bkN < BK_MAX; y++) {
                uint32_t pn = (uint32_t)x * 100 + y; if (pn) bkAddr[bkN++] = pn * 10 - 1; } } break;
    case 7: addRange(31, 199); break;                                 // PowerFlex 4/40: P031..P046 + nhóm A (A051..A196); số không có sẽ tự bỏ qua
    case 8: addRange(1, 699); break;
    case 10: addRange(30, 106); addRange(121, 175); addRange(180, 214); addRange(410, 589); break;   // PF525: P, t, C, L, A (bỏ b, d, F chỉ đọc)
    case 9: for (uint16_t a = 0; a <= 0x0999 && bkN < BK_MAX; a++) if ((a & 0xF) <= 9 && ((a >> 4) & 0xF) <= 9 && ((a >> 8) & 0xF) <= 9) bkAddr[bkN++] = a; break;   // Toshiba 0000..0999 (số thập phân viết kiểu hex)                                  // Danfoss VLT 2800 FC: 001..499 cài đặt, 5xx truyền thông + 6xx bộ đếm (chỉ lưu để xem, không khôi phục)
  }
}

// Thông số KHÔNG ghi khi khôi phục (truyền thông, reset nhà máy, khởi tạo)
// Khôi phục toàn bộ: 0 = ghi bình thường, 1 = luôn bỏ qua (lệnh khởi tạo / chỉ đọc),
// 2 = ghi sau cùng (khoá thông số), 3 = ghi sau cùng (truyền thông), 4 = ghi cuối cùng (ID / baud - ghi xong có thể mất kết nối)
uint8_t restoreClass(uint8_t k, uint16_t a) {
  switch (k) {
    case 1: if (a == 76) return 1; if (a == 88 || a == 89 || a == 92) return 4; return 0;
    case 2: if (a == 0x0403) return 1; if (a == 0x0000) return 2; if ((a >> 8) == 0x0E) return 4; return 0;
    case 3: if (a == 0x0103) return 1; if (a >= 0x0425 && a <= 0x0427) return 4; if (a > 0x0427 && a <= 0x043C) return 3; return 0;
    case 4: { uint16_t pr = a - 999; if ((pr >= 117 && pr <= 124) || (pr >= 331 && pr <= 339) || pr == 539) return 4; if (pr == 549 || pr == 551 || pr == 340) return 3; return 0; }
    case 10: if (a == 53) return 1; if (a >= 123 && a <= 127) return 4; if (a == 121 || a == 122) return 3; return 0;   // PF525: P053 reset, C123..C127
    case 9: if (a == 0x0007 || a == 0x0999) return 1; if (a >= 0x0800 && a <= 0x0899) return 4; return 0;   // Toshiba: tyP khởi tạo; F8xx truyền thông
    case 6: return a == 14219 ? 1 : 0;
    case 7: if (a == 41) return 1; if (a >= 103 && a <= 107) return 4; return 0;
    case 8: if ((a >= 515 && a <= 544) || a >= 600) return 1;     // số đọc ra / bộ đếm / 620 operation mode
            if (a == 18) return 2; if (a == 500 || a == 501) return 4; if (a >= 500) return 3; return 0;
  }
  return 0;
}
bool skipRestore(uint8_t k, uint16_t a) {
  switch (k) {
    case 1: return a == 76 || a == 88 || a == 89 || a == 92;                        // Delta: P76 reset, P88/89/92 truyền thông
    case 2: return (a >> 8) == 0x0E || a == 0x0403 || a == 0x0000;                  // Fuji: nhóm y, H03 khởi tạo, F00 khoá dữ liệu
                                                                                    //   (F00 = 1 ghi trước sẽ khoá hết các thông số sau)
    case 3: return a == 0x0103 || (a >= 0x0425 && a <= 0x043C);                     // Yaskawa: A1-03 khởi tạo, H5-xx
    case 4: { uint16_t pr = a - 999; return (pr >= 117 && pr <= 124) || (pr >= 331 && pr <= 340) || pr == 539 || pr == 549 || pr == 551; } // Mitsubishi truyền thông
    case 10: return a == 53 || (a >= 121 && a <= 127);
    case 9: return a == 0x0007 || a == 0x0999 || (a >= 0x0800 && a <= 0x0899);       // Toshiba: tyP, F8xx
    case 5: return false;
    case 6: return a == 14219;                                                      // FC: 14-22 operation mode (khởi tạo)
    case 7: return a == 41 || (a >= 103 && a <= 107);
    case 8: return a >= 500 || a == 18;                                             // Danfoss FC: 5xx truyền thông, 6xx chỉ đọc, 018 khoá
                                                                                    //   (nhóm 5xx giữ nguyên để không mất kết nối PLC)                               // PowerFlex: P041 reset mặc định, A103..A107 truyền thông
  }
  return false;
}

bool rdVal(uint16_t a, bool w, int32_t& v, uint8_t& rc) {
  if (BRANDS[cfg.inv.brand].parKind == 8) { rc = fcParRd(a, 0, v); return rc == 0; }   // Danfoss FC: a = số thông số
  rc = node.readHoldingRegisters(a, w ? 2 : 1);
  if (rc) return false;
  v = w ? (int32_t)(((uint32_t)node.getResponseBuffer(0) << 16) | node.getResponseBuffer(1)) : (int32_t)node.getResponseBuffer(0);
  return true;
}
bool wrVal(uint16_t a, bool w, int32_t v, uint8_t& rc) {
  if (BRANDS[cfg.inv.brand].parKind == 8) { rc = fcParWr(a, 0, v); return rc == 0; }
  if (w) { node.setTransmitBuffer(0, (uint32_t)v >> 16); node.setTransmitBuffer(1, (uint32_t)v & 0xFFFF); rc = node.writeMultipleRegisters(a, 2); }
  else rc = node.writeSingleRegister(a, (uint16_t)v);
  return rc == 0;
}

String sanitize(const String& n) {
  String r = "";
  for (unsigned int i = 0; i < n.length() && r.length() < 24; i++) {
    char c = n.charAt(i);
    if (isalnum(c) || c == '-' || c == '_') r += c; else if (c == ' ') r += '_';
  }
  return r.length() ? r : String("backup");
}
String bkPath(const String& n) { return "/bk/" + sanitize(n) + ".csv"; }

bool saveBackup(const String& name) {
  File f = LittleFS.open(bkPath(name), "w");
  if (!f) return false;
  uint8_t k = BRANDS[bkBrand].parKind;
  f.printf("#MODBUS-TOOL,%u,%s,%u\n", bkBrand, BRANDS[bkBrand].name, bkN);
  f.println("code,address,value");
  for (uint16_t i = 0; i < bkN; i++) { f.print(codeLabel(k, bkAddr[i])); f.printf(",%u,%ld\n", bkAddr[i], (long)bkVal[i]); yield(); }
  f.close();
  return true;
}
bool loadBackup(const String& name) {
  File f = LittleFS.open(bkPath(name), "r");
  if (!f) return false;
  String l = f.readStringUntil('\n');
  if (!l.startsWith("#MODBUS-TOOL,")) { f.close(); return false; }
  int c1 = l.indexOf(','), c2 = l.indexOf(',', c1 + 1);
  bkBrand = l.substring(c1 + 1, c2).toInt();
  bkN = 0;
  while (f.available() && bkN < BK_MAX) {
    l = f.readStringUntil('\n'); l.trim();
    int p1 = l.indexOf(','), p2 = l.indexOf(',', p1 + 1);
    if (p1 < 0 || p2 < 0) continue;
    String as = l.substring(p1 + 1, p2);
    if (!as.length() || !isDigit(as.charAt(0))) continue;      // bỏ dòng tiêu đề
    bkAddr[bkN] = as.toInt();
    bkVal[bkN] = l.substring(p2 + 1).toInt();
    bkN++;
    yield();
  }
  f.close();
  return true;
}

void addDiff(const String& t) {
  if (job.nd >= 40) return;
  if (job.nd) job.diffs += ",";
  job.diffs += jstr(t.c_str());
  job.nd++;
}

void finishJob() {
  job.on = false;
  const Brand& b = BRANDS[cfg.inv.brand];
  if (job.type == 1) {
    bkN = job.ok; bkBrand = cfg.inv.brand;
    bool okF = fsOk && saveBackup(job.name);
    job.msg = "Sao luu xong: " + String(bkN) + " thong so" + (okF ? " -> da luu file " + sanitize(job.name) : " (LOI luu file)");
  } else if (job.type == 2) {
    job.msg = "So sanh xong: " + String(job.diff) + " thong so khac, " + String(job.same) + " giong, " + String(job.fail) + " khong doc duoc";
  } else {
    if (b.parKind == 3) {                       // Yaskawa: lệnh ENTER lưu vào EEPROM (0900H) - đối chiếu manual
      uint8_t rc; wrVal(0x0900, false, 0, rc);
    }
    job.msg = String(job.full ? "Khoi phuc TOAN BO xong" : "Khoi phuc xong") + ": ghi " + String(job.diff) + ", giong san " + String(job.same) + ", bo qua " + String(job.skip) +
              ", loi " + String(job.fail) + ". Tat bat lai bien tan roi So sanh lai de kiem tra.";
  }
  lastMsg = job.msg;
  LOG.println(job.msg);
}

void jobStep() {
  if (!job.on) return;
  if (job.i >= job.total) {
    if (job.type == 3 && job.dPhase <= 4) {        // ghi các thông số để dành: khoá (2) -> truyền thông (3) -> ID/baud (4)
      if (job.dPhase < 2) job.dPhase = 2;
      while (job.dPhase <= 4) {
        while (job.dPos < job.nDef) {
          uint16_t ii = job.defI[job.dPos++];
          uint8_t kk = BRANDS[cfg.inv.brand].parKind; uint16_t aa = bkAddr[ii];
          if (restoreClass(kk, aa) != job.dPhase) continue;
          uint8_t wrc;
          if (wrVal(aa, BRANDS[cfg.inv.brand].wide32, bkVal[ii], wrc)) { job.diff++; addDiff(codeLabel(kk, aa) + ": -> " + String(bkVal[ii]) + " (ghi sau cung)"); }
          else { job.fail++; addDiff(codeLabel(kk, aa) + ": LOI ghi (" + rcText(wrc) + ")"); }
          return;                                    // mỗi lần gọi ghi 1 thông số
        }
        job.dPhase++; job.dPos = 0;
      }
    }
    finishJob(); return;
  }
  const Brand& b = BRANDS[cfg.inv.brand];
  bool W = b.wide32; uint8_t k = b.parKind;
  uint16_t a = bkAddr[job.i];
  int32_t cur; uint8_t rc;
  bool got = rdVal(a, W, cur, rc);
  if (rc == 0xE2) { if (++job.toRow >= 5) { job.msg = "Dung: thiet bi khong tra loi (5 lan timeout lien tiep)"; job.on = false; lastMsg = job.msg; return; } }
  else job.toRow = 0;

  if (job.type == 1) {                          // sao lưu: giữ lại địa chỉ đọc được (dồn lên đầu mảng)
    if (got) { bkAddr[job.ok] = a; bkVal[job.ok] = cur; job.ok++; }
  } else if (job.type == 2) {                   // so sánh
    if (!got) job.fail++;
    else if (cur != bkVal[job.i]) { job.diff++; addDiff(codeLabel(k, a) + ": sao luu " + String(bkVal[job.i]) + " / hien tai " + String(cur)); }
    else job.same++;
  } else {                                      // khôi phục
    uint8_t cls = job.full ? restoreClass(k, a) : (skipRestore(k, a) ? 1 : 0);
    if (cls == 1) job.skip++;
    else if (got && cur == bkVal[job.i]) job.same++;
    else if (cls >= 2) { if (job.nDef < 48) job.defI[job.nDef++] = job.i; else job.skip++; }   // để ghi sau cùng
    else {
      uint8_t wrc;
      if (wrVal(a, W, bkVal[job.i], wrc)) { job.diff++; addDiff(codeLabel(k, a) + ": " + String(got ? cur : -1) + " -> " + String(bkVal[job.i])); }
      else { job.fail++; addDiff(codeLabel(k, a) + ": LOI ghi (" + rcText(wrc) + ")"); }
    }
  }
  job.i++;
}

String jobStart(const String& type, const String& name) {
  if (job.on || sc.on) return "Dang chay mot tac vu khac";
  if (!fsOk) return "Bo nho file (LittleFS) chua san sang - xem Partition Scheme";
  job = Job();
  job.name = sanitize(name);
  useInv();
  const Brand& b = B();
  if (type == "backup") {
    job.type = 1;
    buildCandidates(b.parKind);
    if (!bkN) return "Hang nay chua co dai thong so de sao luu";
  } else {
    if (!loadBackup(job.name)) return "Khong mo duoc file sao luu";
    if (bkBrand != cfg.inv.brand) return String("File la cua hang ") + (bkBrand < BRAND_COUNT ? BRANDS[bkBrand].name : "?") +
                                         ", dang chon hang " + b.name;
    if (type == "restore") {
      if (cfg.inv.ro) return "Dang CHI DOC - bo tick truoc khi khoi phuc";
      pollInv();
      if (!inv.ok) return "Bien tan khong tra loi: " + rcText(inv.rc);
      if (!isnan(inv.fOut) && inv.fOut > 0.05) return "Bien tan dang chay - DUNG truoc khi khoi phuc";
      if (b.wide32) node.writeSingleCoil(64, 1);   // Danfoss: coil 65 = ghi vào EEPROM - đối chiếu manual
      job.type = 3;
    } else job.type = 2;
  }
  job.total = bkN;
  job.on = true;
  devMode = 'n';
  job.msg = "Dang chay...";
  return "";
}

File upFile;
void handleUploadData() {
  HTTPUpload& u = server.upload();
  if (u.status == UPLOAD_FILE_START) {
    String n = u.filename; if (n.endsWith(".csv")) n = n.substring(0, n.length() - 4);
    upFile = LittleFS.open(bkPath(n), "w");
  } else if (u.status == UPLOAD_FILE_WRITE) { if (upFile) upFile.write(u.buf, u.currentSize); }
  else if (u.status == UPLOAD_FILE_END)   { if (upFile) upFile.close(); }
}

// =====================================================================
//  TRANG WEB
// =====================================================================
const char PAGE[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="vi"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Modbus Tool</title>
<style>
.warn{color:#7c3aed;font-weight:700}
button{-webkit-user-select:none;user-select:none;-webkit-touch-callout:none;-webkit-tap-highlight-color:transparent}
.xfc,.xjog{touch-action:none}
body{font-family:system-ui,Arial,sans-serif;margin:0;background:#eef1f5;color:#1d2433}
.wrap{max-width:480px;margin:auto;padding:12px}
h1{font-size:20px;margin:6px 0 12px} h2{font-size:15px;margin:0 0 8px;color:#334}
.card{background:#fff;border-radius:12px;padding:12px;margin-bottom:10px;box-shadow:0 1px 3px #0002}
.big{font-size:42px;font-weight:700;text-align:center} .big small{font-size:17px;color:#667}
.grid{display:grid;grid-template-columns:1fr 1fr;gap:8px} .g3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px}
.kv{background:#f5f7fa;border-radius:8px;padding:7px} .kv b{display:block;font-size:18px} .kv span{font-size:11.5px;color:#667}
button{font-size:16px;padding:13px 0;border:0;border-radius:10px;color:#fff;width:100%;font-weight:600;background:#475569}
.fwd{background:#16a34a}.rev{background:#2563eb}.stop{background:#dc2626}.rst{background:#6b7280}.save{background:#7c3aed}.wr{background:#b45309}
.home{font-size:20px;padding:26px 0;margin-bottom:10px}
.hinv{background:#1d4ed8}.hpm{background:#c2410c}.hscan{background:#0f766e}
.back{background:none;color:#1d4ed8;width:auto;padding:4px 0;font-size:15px}
label{font-size:12.5px;color:#556;display:block;margin:7px 0 3px}
input,select{font-size:17px;padding:8px;width:100%;box-sizing:border-box;border:1px solid #ccd;border-radius:8px;background:#fff}
input[type=checkbox]{width:auto;transform:scale(1.3);margin-right:6px}
.row{display:flex;gap:8px;align-items:flex-end}
.note{font-size:12px;color:#667;margin-top:6px}
.ok{color:#16a34a}.bad{color:#dc2626}
table{width:100%;border-collapse:collapse;font-size:13.5px;margin-top:6px} td,th{border-bottom:1px solid #eee;padding:5px;text-align:left}
.v{display:none} .locked{opacity:.35;pointer-events:none}
.dev{display:flex;justify-content:space-between;align-items:center;padding:10px;border:1px solid #dde;border-radius:10px;margin-bottom:6px;background:#fafbfd}
.dev b{font-size:15px} .dev span{font-size:12px;color:#667} .dev button{width:auto;padding:6px 10px;font-size:13px;background:#94a3b8}
canvas{width:100%;height:150px;display:block}
.pill{display:inline-block;padding:2px 8px;border-radius:10px;font-size:12px;background:#e2e8f0;margin-left:6px}
</style></head><body><div class="wrap">

<!-- ================= TRANG CHỦ ================= -->
<div id="home" class="v">
  <h1>Modbus Tool <span class="pill">ESP32 · 2026.12.01m</span></h1>
  <button class="home hinv" onclick="go('inv')">⚙ BIẾN TẦN</button>
  <button class="home hpm" onclick="go('pm')">⚡ ĐỒNG HỒ ĐO ĐIỆN</button>
  <button class="home" style="background:#0e7490" onclick="go('dual')">⇅ 2 BIẾN TẦN / 1 TRANG</button>
  <button class="home" style="background:#b91c1c" onclick="go('tc')">🌡 ĐỒNG HỒ NHIỆT RKC</button>
  <button class="home hscan" onclick="go('scan')">🔍 DÒ TÌM THIẾT BỊ</button>
  <button class="home" style="background:#be123c" onclick="go('diag')">🩺 CHẨN ĐOÁN LỖI BIẾN TẦN</button>
  <button class="home" style="background:#6d28d9" onclick="go('sniff')">👂 NGHE ĐƯỜNG 485 (PLC ↔ THIẾT BỊ)</button>
  <button class="home" style="background:#334155" onclick="go('ota');$('otaver').textContent=document.querySelector('h1 .pill').textContent;netLoad()">⬆ CẬP NHẬT PHẦN MỀM / WIFI INTERNET</button>
  <div class="card"><h2>Thiết bị đã lưu</h2><div id="devlist"></div>
    <div class="note">Bấm tên để mở ngay với cài đặt đã lưu. Lưu từ trang Biến tần / Đồng hồ.</div></div>
</div>

<!-- ================= BIẾN TẦN ================= -->
<div id="inv" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>Biến tần <span id="iconn"></span></h1>
  <div class="card"><h2>Kết nối</h2>
    <label>Hãng / dòng</label><select id="ib"></select>
    <div class="grid">
      <div><label>Slave ID</label><input id="iid" type="number" min="1" max="247"></div>
      <div><label>Baud</label><select id="ibaud"></select></div>
    </div>
    <label>Khung truyền</label><select id="ifr"></select>
    <label style="font-size:15px;color:#1d2433;margin-top:10px"><input type="checkbox" id="iro">Chỉ đọc (khoá điều khiển và ghi)</label>
    <div class="grid" style="margin-top:8px">
      <button class="save" onclick="saveInv()">Lưu & kết nối</button>
      <button onclick="saveDev('inv')">+ Lưu vào danh sách</button>
    </div>
    <button style="background:#475569;margin-top:8px" onclick="rawTest()">Kiểm tra khung truyền (xem byte gửi / nhận)</button>
    <div id="rawres"></div>
    <div class="note" id="inote"></div>
  </div>

  <div class="card"><div class="big"><span id="fout">--</span> <small>Hz ra</small></div>
    <div style="text-align:center" id="state">--</div></div>
  <div class="card grid">
    <div class="kv"><span>Tần số đặt (Hz)</span><b id="fcmd">--</b></div>
    <div class="kv"><span>Dòng ra (A)</span><b id="iout">--</b></div>
    <div class="kv"><span>Áp ra (V)</span><b id="vout">--</b></div>
    <div class="kv"><span>Áp DC bus (V)</span><b id="vdc">--</b></div>
    <div class="kv"><span id="loadlbl">Tải motor (%)</span><b id="load">--</b></div>
    <div class="kv xf xp"><span>Công suất motor (kW)</span><b id="ikwh">--</b></div>
    <div class="kv xf"><span>Giờ chạy motor (h)</span><b id="irunh">--</b></div>
    <div class="kv xf"><span>Giờ cấp điện biến tần (h)</span><b id="ionh">--</b></div>
    <div class="kv xf"><span>Số lần khởi động</span><b id="istarts">--</b></div>
    <div class="kv"><span>Mã lỗi</span><b id="err">--</b></div>
    <div class="kv"><span>Trạng thái (bin)</span><b id="sts" style="font-size:13px">--</b></div>
  </div>

  <div class="card ctl"><h2>Điều khiển</h2>
    <div style="text-align:center;font-size:30px;font-weight:700;margin:4px 0"><span id="hzv">10.0</span> <small style="font-size:15px">Hz</small></div>
    <input type="range" id="hzs" min="0" max="60" step="0.5" value="10" style="width:100%;height:36px"
      oninput="$('hzv').textContent=Number(this.value).toFixed(1);$('hz').value=this.value" onchange="setHz()">
    <div style="display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-top:6px">
      <button onclick="stepHz(-1)">− 1</button><button onclick="stepHz(-0.1)">− 0.1</button><button onclick="stepHz(0.1)">+ 0.1</button><button onclick="stepHz(1)">+ 1</button>
    </div>
    <div class="row" style="margin-top:6px"><input type="number" id="hz" min="0" step="0.5" value="10">
      <button style="flex:0 0 90px" onclick="setHz()">Đặt Hz</button></div>
    <div class="g3" style="margin-top:8px">
      <button onclick="quickHz(10)">10 Hz</button><button onclick="quickHz(25)">25 Hz</button><button onclick="quickHz(50)">50 Hz</button>
    </div>
    <div class="grid" style="margin-top:8px">
      <button class="fwd" onclick="cmd('fwd')">▶ Thuận</button>
      <button class="rev" onclick="cmd('rev')">◀ Nghịch</button>
      <button class="stop" onclick="cmd('stop')" style="grid-column:1/3;padding:20px 0;font-size:20px">■ DỪNG</button>
      <button class="rst" onclick="cmd('reset')" style="grid-column:1/3">Reset lỗi</button>
      <button class="xjog" onpointerdown="jogDown('jog',event)" onpointerup="jogUp()" onpointerleave="jogUp()" onpointercancel="jogUp()" oncontextmenu="return false" onselectstart="return false" ontouchstart="event.preventDefault();jogDown('jog')" ontouchend="event.preventDefault();jogUp()" style="display:none;background:#7c3aed;touch-action:none">Jog thuận ▶ (giữ nút)</button>
      <button class="xjog" onpointerdown="jogDown('jogr',event)" onpointerup="jogUp()" onpointerleave="jogUp()" onpointercancel="jogUp()" oncontextmenu="return false" onselectstart="return false" ontouchstart="event.preventDefault();jogDown('jogr')" ontouchend="event.preventDefault();jogUp()" style="display:none;background:#6d28d9;touch-action:none">◀ Jog nghịch (giữ nút)</button>
      <div class="xjog" style="display:none;grid-column:1/3;background:#f3f0ff;border-radius:10px;padding:8px">
        <label>Tần số Jog (<span id="jogpar">thông số 213</span>, Hz) – hiện tại: <b id="jogcur">--</b></label>
        <div style="display:flex;gap:8px;margin-top:4px"><input id="joghz" type="number" step="0.1" min="0" max="60" value="10" style="flex:1"><button style="background:#6d28d9;flex:1" onclick="jogSet()">Ghi tần số Jog</button></div>
      </div>
      <button class="xfc" onclick="cmd('coast')" style="display:none;background:#9a3412">Dừng tự do (coast)</button>
    </div>
  </div>
  <div class="card"><div id="imsg" class="note" style="margin:0"></div>
    <div class="note" id="ipk" style="margin-top:6px"></div>
    <button style="padding:5px 8px;font-size:12px;width:auto;background:#475569" onclick="fetch('/api/pkreset')">Xoá thống kê</button></div>

  <div class="card"><h2>Thông số theo mã của hãng</h2>
    <div class="row"><div style="flex:1"><label id="phint">Mã thông số</label><input id="pcode"></div>
      <button style="flex:0 0 80px" onclick="parRd()">Đọc</button></div>
    <div class="row" style="margin-top:6px"><input id="pval" placeholder="Giá trị ghi (số nguyên thô)">
      <button class="wr" style="flex:0 0 80px" onclick="parWr()">Ghi</button></div>
    <div id="pres" class="note"></div>
  </div>
  <div class="card"><h2>Sao lưu / Khôi phục thông số</h2>
    <div class="row"><input id="bkname" placeholder="Tên bản sao lưu (vd C05_Fuji_90kW)">
      <button style="flex:0 0 100px;background:#0f766e" onclick="bkStart('backup')">Đọc hết &amp; lưu</button></div>
    <div class="note">Đọc toàn bộ thông số của biến tần (vd Delta VFD-M: P00–P157, khoảng 1–2 phút), lưu thành 1 bản. Xong bấm <b>Xem</b> để xem bảng trên điện thoại, hoặc <b>Tải về</b> file .csv mở bằng Excel.</div>
    <label style="font-size:14px;color:#1d2433;margin-top:6px"><input type="checkbox" id="bkall">Khôi phục <b>toàn bộ</b>: ghi cả thông số truyền thông, khoá (vd 5xx, 018 / F00 / y..) – ghi <b>sau cùng</b>, ID &amp; baud ghi cuối cùng</label>
    <div id="bkprog" class="note"></div>
    <div id="bkdiff" style="font-size:12.5px;max-height:220px;overflow:auto"></div>
    <h2 style="margin-top:10px">Các bản đã lưu</h2>
    <div id="bklist"></div>
    <div id="bkview"></div>
    <label>Tải lên file .csv (từ điện thoại / máy tính)</label>
    <div class="row"><input type="file" id="bkfile" accept=".csv"><button style="flex:0 0 90px" onclick="bkUpload()">Tải lên</button></div>
    <div class="note">Khôi phục: chỉ ghi vào biến tần <b>cùng hãng</b>, đang <b>dừng</b>, đã bỏ tick Chỉ đọc. Chỉ ghi thông số khác; bỏ qua thông số truyền thông và lệnh reset nhà máy. Xong thì tắt bật lại biến tần rồi bấm So sánh để kiểm tra.</div>
  </div>
  <div class="card" id="rawinv"></div>
</div>

<!-- ================= ĐỒNG HỒ NHIỆT ================= -->
<div id="tc" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>Đồng hồ nhiệt RKC</h1>
  <div class="card"><h2>Kết nối</h2>
    <div class="grid">
      <div><label>Giao thức</label><select id="tcp"><option value="0">Tự nhận</option><option value="1">RKC (chuẩn CB)</option><option value="2">Modbus RTU (Z-1021)</option></select></div>
      <div><label>Baud (bPS)</label><select id="tcb"><option value="9600">9600 (bPS 2)</option><option value="19200">19200 (bPS 3)</option><option value="4800">4800 (bPS 1)</option><option value="2400">2400 (bPS 0)</option></select></div>
      <div><label>Khung (bIT)</label><select id="tcf"><option value="0">8N1 (bIT 0)</option><option value="1">8N2 (bIT 1)</option><option value="4">7E1 (bIT 2)</option><option value="5">7O1 (bIT 4)</option><option value="2">8E1 (Modbus 6)</option><option value="3">8O1 (Modbus 7)</option></select></div>
      <div><label>Số lẻ (chỉ Modbus)</label><select id="tcd"><option value="1">1 số lẻ (140.0)</option><option value="0">Không lẻ (140)</option><option value="2">2 số lẻ</option></select></div>
    </div>
    <label>Địa chỉ (Add) – nhiều cái cách nhau dấu phẩy</label><input id="tcids" placeholder="vd 0 hoặc 1,2,3">
    <label>Tên (tuỳ chọn, cùng thứ tự)</label><input id="tcnm" placeholder="vd Oven 3,Oven 4">
    <div class="grid" style="margin-top:8px">
      <button class="save" onclick="tcSaveCfg()">Lưu & đọc</button>
      <button style="background:#0f766e" onclick="tcScan()">🔍 Dò địa chỉ 0–99</button>
    </div>
    <div id="tcscan" class="note"></div>
    <div class="note">Trên đồng hồ: giữ <b>SET</b> rồi bấm <b>&lt;R/S</b> → xem <b>Add</b> (địa chỉ, mặc định 0), <b>bPS</b> (2 = 9600), <b>bIT</b> (0 = 8N1). Đổi xong phải <b>tắt/bật nguồn</b>. Dây CB900: <b>14 T/R(A) → A+</b>, <b>15 T/R(B) → B−</b>, 13 SG (GND). CB thường dùng giao thức RKC; bản có mã Z-1021 dùng Modbus – để "Tự nhận" nếu chưa biết.</div>
  </div>
  <div id="tclist"></div>
  <div class="card" id="tcparcard" style="display:none"><h2 id="tcpartitle">Thông số</h2>
    <div class="grid"><button style="background:#0f766e" onclick="tcCsv()">⬇ Tải CSV</button><button style="background:#94a3b8" onclick="$('tcparcard').style.display='none'">Đóng</button></div>
    <div class="note">Số lẻ phải khớp màn hình đồng hồ. Ghi qua RS-485 sẽ lưu vào EEPROM (chịu ~100.000 lần ghi) – không ghi liên tục.</div>
    <table id="tcpar"></table>
  </div>
  <div class="card"><div class="note" id="tcmsg"></div><div class="note" id="tcraw" style="word-break:break-all"></div></div>
</div>

<!-- ================= ĐỒNG HỒ ================= -->
<div id="pm" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>Đồng hồ điện <span id="pconn"></span></h1>
  <div class="card"><h2>Kết nối</h2>
    <label>Model đồng hồ</label><select id="pmod"></select>
    <div class="grid">
      <div><label>Slave ID</label><input id="pid" type="number" min="1" max="247"></div>
      <div><label>Baud</label><select id="pbaud"></select></div>
    </div>
    <label>Khung truyền</label><select id="pfr"></select>
    <label style="font-size:15px;color:#1d2433;margin-top:8px"><input type="checkbox" id="pm1" checked>Trừ 1 khi gửi (kiểu đánh số Schneider)</label>
    <label style="font-size:15px;color:#1d2433"><input type="checkbox" id="psw">Đảo thứ tự 2 word (khi số float ra vô lý)</label>
    <div class="grid" style="margin-top:8px">
      <button class="save" onclick="savePm()">Lưu & kết nối</button>
      <button onclick="saveDev('pm')">+ Lưu vào danh sách</button>
    </div>
    <div class="note">Đặt giống menu Communication trên đồng hồ. Số đọc dạng float32. Tần số phải ra khoảng 50 Hz; nếu ra "--" hoặc số vô lý thì thử bỏ tick "Trừ 1". Đối chiếu register list của đúng model.</div>
  </div>
  <div class="card"><div class="big"><span id="phz">--</span> <small>Hz</small></div></div>
  <div class="card grid">
    <div class="kv"><span>Áp pha TB L-N (V)</span><b id="pvln">--</b></div>
    <div class="kv"><span>Áp dây TB L-L (V)</span><b id="pvll">--</b></div>
    <div class="kv"><span>Dòng TB (A)</span><b id="pia">--</b></div>
    <div class="kv"><span>Công suất tổng (kW)</span><b id="pkw">--</b></div>
    <div class="kv"><span>Cos φ</span><b id="ppf">--</b></div>
    <div class="kv"><span>I1 / I2 / I3 (A)</span><b id="pi" style="font-size:14px">--</b></div>
    <div class="kv"><span>V1N / V2N / V3N</span><b id="pvn" style="font-size:14px">--</b></div>
    <div class="kv"><span>V12 / V23 / V31</span><b id="pvl" style="font-size:14px">--</b></div>
    <div class="kv" style="grid-column:1/3"><span>Pa / Pb / Pc (kW) · P tổng</span><b id="ppx" style="font-size:14px">--</b></div>
    <div class="kv" style="grid-column:1/3"><span>Điện năng nhận (kWh)</span><b id="pkwh">--</b></div>
  </div>
  <div class="card" id="rawpm"></div>
</div>

<!-- ================= CHẨN ĐOÁN ================= -->
<div id="sniff" class="v">
  <button class="back" onclick="snStop();go('home')">← Trang chủ</button>
  <h1>Nghe đường 485</h1>
  <div class="card">
    <div class="note"><b>Chỉ nghe, không gửi gì.</b> Nối A+/B− của module song song vào đường dây đang chạy (PLC ↔ biến tần / đồng hồ), không tháo dây PLC. Nếu module có điện trở 120 Ω và đường dây đã có điện trở 2 đầu, gỡ điện trở trên module. Không cần nối GND nếu 2 bên khác điện thế.</div>
    <div class="grid">
      <div><label>Baud</label><select id="snb"><option>9600</option><option>19200</option><option>4800</option><option>38400</option><option>2400</option><option>57600</option><option>115200</option></select></div>
      <div><label>Khung truyền</label><select id="snf"><option value="0">8N1</option><option value="1">8N2</option><option value="2">8E1 (Even)</option><option value="3">8O1 (Odd)</option><option value="4">7E1</option><option value="5">7O1</option></select></div>
      <div><label>Giao thức</label><select id="snp"><option value="0">Tự nhận (Modbus + Danfoss FC + RKC)</option><option value="1">Chỉ Modbus RTU</option><option value="2">Chỉ Danfoss FC</option><option value="3">Chỉ RKC (đồng hồ nhiệt)</option></select></div>
      <div><label>Danfoss: tham chiếu max (Hz, thông số 205)</label><input id="snmax" type="number" value="100"></div>
    </div>
    <div class="grid" style="margin-top:8px">
      <button class="hscan" style="background:#0f766e" onclick="snStart()">Bắt đầu nghe</button>
      <button class="stop" onclick="snStop()">Dừng</button>
      <button style="background:#7c3aed" onclick="snAuto()">Tự dò baud / khung</button>
      <button style="background:#475569" onclick="location.href='/api/sniff/csv'">Tải CSV</button>
    </div>
    <div id="snst" class="note" style="margin-top:6px">--</div>
  </div>
  <div class="card"><h2>Phân tích: master đang hỏi / ra lệnh gì</h2><div id="snsum" style="font-size:13px">--</div></div>
  <div class="card"><h2>Nhật ký (mới nhất ở trên)</h2><div id="snlog" style="font-family:monospace;font-size:11.5px;white-space:pre-wrap;max-height:340px;overflow:auto">--</div></div>
</div>


<div id="ota" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>Cập nhật phần mềm (OTA)</h1>
  <div class="card"><h2>1. Cập nhật từ Internet</h2>
    <div class="note">Phiên bản đang chạy: <b id="nver">--</b> · WiFi Internet: <b id="nst">--</b></div>
    <div class="grid">
      <div><label>Tên WiFi có Internet</label><input id="nssid" placeholder="vd WiFi văn phòng / điện thoại phát"></div>
      <div><label>Mật khẩu (để trống = giữ cũ)</label><input id="npass" type="password"></div>
    </div>
    <button style="background:#0f766e;margin-top:6px" onclick="netScan()">📶 Dò WiFi xung quanh</button>
    <div id="nscan" class="note"></div>
    <label>Địa chỉ chỗ chứa bản mới (thư mục có version.txt + firmware.bin)</label>
    <input id="nurl" placeholder="https://raw.githubusercontent.com/TEN/modbus-tool-fw/main/esp32">
    <div class="grid" style="margin-top:8px">
      <button style="background:#475569" onclick="netSave()">Lưu &amp; kết nối WiFi</button>
      <button style="background:#0f766e" onclick="netCheck()">Kiểm tra bản mới</button>
    </div>
    <button id="nupd" style="background:#b45309;margin-top:8px;display:none" onclick="netUpd()">Cập nhật từ Internet</button>
    <div style="background:#e5e7eb;border-radius:8px;height:18px;margin-top:8px;overflow:hidden"><div id="nbar" style="background:#b45309;height:100%;width:0%"></div></div>
    <div id="nmsg" class="note" style="margin-top:6px"></div>
  </div>
  <div class="card"><h2>2. Cập nhật bằng file .bin (gửi qua Zalo / email)</h2>
    <div class="note">Bản đang chạy: <b id="otaver"></b>. Không cần cắm cáp USB.<br>
    <b>1.</b> Trên máy tính, Arduino IDE: <b>Sketch → Export compiled Binary</b> (Ctrl+Alt+S). Chờ biên dịch xong.<br>
    <b>2.</b> Sketch → Show Sketch Folder: lấy file <b>Modbus_Tool_ESP32.ino.esp32s3.bin</b>. KHÔNG dùng file có chữ bootloader / partitions / merged.<br>
    <b>3.</b> Chép file sang điện thoại (Zalo, cáp…) hoặc dùng laptop vào WiFi Modbus-Tool, chọn file bên dưới, bấm Cập nhật.<br>
    <b>Dừng biến tần trước khi cập nhật</b> – trong lúc cập nhật tool không gửi lệnh nữa. Danh sách thiết bị và file sao lưu được giữ nguyên.</div>
    <input type="file" id="otaf" accept=".bin" style="margin-top:8px">
    <button style="background:#0f766e;margin-top:8px" onclick="otaGo()">Cập nhật</button>
    <div style="background:#e5e7eb;border-radius:8px;height:18px;margin-top:8px;overflow:hidden"><div id="otabar" style="background:#0f766e;height:100%;width:0%"></div></div>
    <div id="otast" class="note" style="margin-top:6px"></div>
  </div>
</div>
<div id="diag" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>Chẩn đoán lỗi <span id="dconn"></span></h1>
  <div class="card"><div id="dinfo" class="note" style="margin:0">--</div>
    <div class="grid" style="margin-top:8px">
      <button style="background:#be123c" onclick="diagRun()">Đọc & chẩn đoán</button>
      <button onclick="go('inv')">Đổi kết nối</button>
    </div>
  </div>
  <div class="card"><h2>Lỗi hiện tại</h2><div id="dcur">--</div></div>
  <div class="card"><h2>Kiểm tra từ số liệu đang đo</h2><div id="dlive">--</div></div>
  <div class="card"><h2>Lịch sử lỗi / cảnh báo</h2><div id="dhist">--</div></div>
  <div class="card"><h2>Hướng dẫn xử lý</h2><div id="dhelp" class="note" style="margin:0">--</div></div>
  <div class="card grid">
    <button class="rst" onclick="cmd('reset').then(diagRun)">Reset lỗi</button>
    <button style="background:#0f766e" onclick="diagSave()">Lưu báo cáo (.txt)</button>
  </div>
</div>

<!-- ================= DÒ TÌM ================= -->
<div id="scan" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>Dò tìm thiết bị</h1>
  <div class="card">
    <label>Baud cần thử</label><div id="sbauds"></div>
    <label>Khung truyền cần thử</label><div id="sfrs"></div>
    <div class="grid">
      <div><label>ID từ</label><input id="sfrom" type="number" value="1" min="1" max="247"></div>
      <div><label>ID đến</label><input id="sto" type="number" value="32" min="1" max="247"></div>
    </div>
    <label style="font-size:15px;color:#1d2433;margin-top:10px"><input type="checkbox" id="ssof" checked>Dừng ngay khi tìm thấy thiết bị</label>
    <div class="grid" style="margin-top:8px">
      <button class="hscan" style="background:#0f766e" onclick="scanStart()">Bắt đầu dò</button>
      <button class="stop" onclick="scanStop()">Dừng dò</button>
    </div>
    <button style="background:#9a3412;margin-top:8px" onclick="go('fc')">Danfoss đời cũ (VLT 2800) – dò bằng FC protocol</button>
    <div class="note">Gửi lệnh đọc 1 thanh ghi tới từng ID. Thiết bị trả lời (kể cả báo lỗi) là tìm thấy. Sau đó tool thử thanh ghi giám sát của từng hãng để gợi ý hãng. Bấm <b>Dùng</b> để tự điền và kết nối.<br>ID mặc định nhà máy: Yaskawa <b>31</b> (1F hex), PowerFlex 4 <b>100</b> → để "ID đến" ≥ 100 nếu chưa biết.</div>
  </div>
  <div class="card"><div id="sprog">--</div><div id="sres"></div></div>
</div>

<div id="fc" class="v">
  <button class="back" onclick="go('scan')">← Quay lại dò tìm</button>
  <h1>Danfoss FC protocol</h1>
  <div class="card">
    <div class="note">Cho biến tần Danfoss đời cũ <b>VLT 2800 / VLT 5000 / FCD 300</b> chạy giao thức riêng FC (không phải Modbus). Đấu A+ → chân <b>68</b>, B− → chân <b>69</b>. Khung truyền cố định <b>8E1</b>. Tool <b>chỉ đọc</b>: control word gửi đi = 0000 (bit 10 = 0) nên biến tần bỏ qua, không chạy / dừng. Tháo dây PLC ra trước khi dò.</div>
    <div class="grid">
      <div><label>Baud (thông số 501)</label><select id="fcb"><option value="9600">9600 [5]</option><option value="4800">4800 [4]</option><option value="2400">2400 [3]</option><option value="1200">1200 [2]</option></select></div>
      <div><label>Kiểu địa chỉ</label><select id="fcf"><option value="2">Thử cả hai</option><option value="1">Danfoss (80h + ID)</option><option value="0">USS / Profidrive (ID)</option></select></div>
      <div><label>ID từ (thông số 500)</label><input id="fcfrom" type="number" value="1" min="1" max="126"></div>
      <div><label>ID đến</label><input id="fcto" type="number" value="31" min="1" max="126"></div>
    </div>
    <div class="grid" style="margin-top:8px">
      <button class="hscan" style="background:#0f766e" onclick="fcScan()">Dò FC</button>
      <button class="stop" onclick="fcStopFlag=true">Dừng</button>
    </div>
    <div id="fcprog" style="margin-top:8px">--</div>
    <div id="fcraw" style="font-family:monospace;font-size:12px;word-break:break-all;margin-top:6px"></div>
  </div>
  <div class="card" id="fccard" style="display:none">
    <h2>Đã tìm thấy: <span id="fcwho"></span></h2>
    <button onclick="fcReadAll()">Đọc các thông số chính</button>
    <div id="fcres"></div>
    <div class="grid" style="margin-top:8px">
      <div><label>Đọc thông số số (vd 518)</label><input id="fcp" type="number" value="518"></div>
      <div><label>Index (mảng, vd 615 → 1)</label><input id="fci" type="number" value="0"></div>
    </div>
    <button onclick="fcOne()">Đọc</button>
    <div id="fcone"></div>
  </div>
</div>

<div id="dual" class="v">
  <button class="back" onclick="go('home')">← Trang chủ</button>
  <h1>2 biến tần</h1>
  <div class="card"><label>Máy trên</label><select id="dselA" onchange="dualSel()"></select><div id="dbodyA"></div></div>
  <div class="card"><label>Máy dưới</label><select id="dselB" onchange="dualSel()"></select><div id="dbodyB"></div></div>
  <div class="note">Chọn 2 biến tần trong danh sách đã lưu (lưu từ trang Biến tần). Tool đọc luân phiên, mỗi máy cập nhật khoảng 1 giây. Trang này chỉ đọc, không điều khiển.</div>
</div>

<div id="found" class="v">
  <button class="back" onclick="go('scan')">← Quay lại dò tìm</button>
  <h1>Thiết bị vừa tìm thấy</h1>
  <div class="card">
    <h2>Thông số truyền thông (đã dò được)</h2>
    <div class="grid">
      <div class="kv"><span>Slave ID</span><b id="fid">--</b></div>
      <div class="kv"><span>Baud</span><b id="fbaud">--</b></div>
      <div class="kv"><span>Khung truyền</span><b id="ffr">--</b></div>
      <div class="kv"><span>Trả lời</span><b id="fexc">--</b></div>
    </div>
  </div>
  <div class="card">
    <h2>Chọn hãng / đời máy</h2>
    <div id="fcand"></div>
    <div id="fman" style="margin-top:10px;border-top:1px solid #e5e7eb;padding-top:8px">
      <label style="font-size:15px;color:#1d2433"><input type="radio" name="fb" value="-1" onchange="fPick(-1)">Không có trong bảng – nhập tay</label>
      <div id="fmanbox" style="display:none">
        <label>Model / đời máy (theo tem nhãn, vd CIMR-SB4A0180ABA)</label><input id="fmodel" maxlength="15" placeholder="tối đa 15 ký tự, không dấu">
        <label>Đọc theo hồ sơ hãng gần nhất</label><select id="fall" onchange="fShowNote()"></select>
      </div>
    </div>
    <div class="note" id="fnote"></div>
    <label style="font-size:15px;color:#1d2433;margin-top:8px"><input type="checkbox" id="fro" checked>Chỉ đọc (khoá điều khiển và ghi)</label>
    <div class="grid" style="margin-top:8px">
      <button style="background:#7c3aed" onclick="fSave(false)">Lưu &amp; mở trang Biến tần</button>
      <button style="background:#475569" onclick="fSave(true)">+ Lưu vào danh sách</button>
    </div>
    <div class="note">Tool chỉ gợi ý: những hãng dùng chung bảng thanh ghi (vd Fuji &gt;=30kW / &lt;=22kW, các dòng Yaskawa) đều đọc được. Chọn đúng model theo tem nhãn biến tần.</div>
  </div>
</div>

</div>
<script>
const $=id=>document.getElementById(id);
const BAUDS=[2400,4800,9600,19200,38400];
const FR=['8N1','8N2','8E1 (Even)','8O1 (Odd)'];
let C=null, timer=null, view='home', hist=[];
const f=(v,n)=>v===null||v===undefined?'--':Number(v).toFixed(n);
function opts(el,arr,val){el.innerHTML=arr.map((t,i)=>'<option value="'+i+'">'+t+'</option>').join('');el.value=val;}
async function J(u){ for(let i=0;i<10;i++){ const d=await (await fetch(u,{cache:'no-store'})).json(); if(!d||!d.busy) return d; await new Promise(r=>setTimeout(r,300)); } return {ok:false,msg:'ESP đang bận, thử lại'}; }

// ---------- cấu hình ----------
async function loadCfg(){
  C=await J('/api/cfg');
  opts($('ib'),C.brands.map(b=>b.name),C.inv.brand);
  $('iid').value=C.inv.id; opts($('ibaud'),BAUDS,BAUDS.indexOf(C.inv.baud)); opts($('ifr'),FR,C.inv.fr);
  $('iro').checked=C.inv.ro==1; lockCtl(); brandInfo(C.inv.brand);
  $('pid').value=C.pm.id; opts($('pbaud'),BAUDS,BAUDS.indexOf(C.pm.baud)); opts($('pfr'),FR,C.pm.fr);
  opts($('pmod'),C.meters.map(m=>m.name),C.pm.brand); $('pm1').checked=(C.pm.ro&1)==1; $('psw').checked=(C.pm.ro&2)==2;
  $('pmod').onchange=()=>{ const m=C.meters[$('pmod').value]; $('pm1').checked=m.m1==1; $('rm_pm').checked=m.m1==1; $('rf_pm').checked=m.fc04==1; };
  $('rf_pm').checked=C.meters[C.pm.brand].fc04==1; $('rm_pm').checked=C.meters[C.pm.brand].m1==1;
  renderDevs();
}
function brandInfo(b){ const B=C.brands[b]; $('inote').textContent='Cài trên thiết bị: '+B.note; $('phint').textContent='Mã thông số (vd '+B.hint+')'; }
$('ib').onchange=()=>{ brandInfo($('ib').value); };   // đổi hãng: GIỮ nguyên ID, baud, khung đang có (vd vừa dò được)
function lockCtl(){ document.querySelectorAll('.ctl').forEach(e=>e.classList.toggle('locked',$('iro').checked)); }
$('iro').onchange=lockCtl;
function invQ(){ return 'b='+$('ib').value+'&id='+$('iid').value+'&baud='+BAUDS[$('ibaud').value]+'&fr='+$('ifr').value+'&ro='+($('iro').checked?1:0); }
function pmQ(){ return 'b='+$('pmod').value+'&m1='+($('pm1').checked?1:0)+'&sw='+($('psw').checked?1:0)+'&id='+$('pid').value+'&baud='+BAUDS[$('pbaud').value]+'&fr='+$('pfr').value; }
async function saveInv(){ await fetch('/api/savecfg?t=inv&'+invQ()); hist=[]; await loadCfg(); pollInv(); }
async function savePm(){ await fetch('/api/savecfg?t=pm&'+pmQ()); await loadCfg(); pollPm(); }
async function saveDev(t){
  const name=prompt('Tên thiết bị (không dấu, tối đa 15 ký tự):', t=='inv'?C.brands[$('ib').value].name.slice(0,12)+' '+$('iid').value:C.meters[$('pmod').value].name.replace('Schneider ','').slice(0,12)+' '+$('pid').value);
  if(!name) return;
  if(t=='inv') await saveInv(); else await savePm();
  const d=await J('/api/dev/save?t='+t+'&name='+encodeURIComponent(name));
  alert(d.ok?'Đã lưu vào danh sách':'Danh sách đầy (tối đa 8)'); loadCfg();
}
function renderDevs(){
  const L=C.devs; if(!L.length){ $('devlist').innerHTML='<div class="note">Chưa có thiết bị nào.</div>'; return; }
  $('devlist').innerHTML=L.map(d=>'<div class="dev"><div onclick="openDev('+d.i+')" style="flex:1;cursor:pointer"><b>'+d.name+'</b><br><span>'+
   (d.type==0?C.brands[d.brand].name:C.meters[d.brand].name)+' · ID '+d.id+' · '+d.baud+' '+FR[d.fr]+(d.type==0&&d.ro?' · chỉ đọc':'')+
   '</span></div><button onclick="delDev('+d.i+')">Xoá</button></div>').join('');
}
async function openDev(i){ const d=await J('/api/dev/load?i='+i); hist=[]; await loadCfg(); go(d.type==0?'inv':'pm'); }
async function delDev(i){ if(confirm('Xoá thiết bị này khỏi danh sách?')){ await fetch('/api/dev/del?i='+i); loadCfg(); } }

// ---------- biến tần ----------
function conn(el,ok,rc){ $(el).innerHTML=ok?'<span class="ok" style="font-size:13px">● đã kết nối</span>':'<span class="bad" style="font-size:13px">● '+rc+'</span>'; }
let pollBusy=false;
async function pollInv(){
  if(pollBusy) return; pollBusy=true;
  try{ const d=await J('/api/inv'); conn('iconn',d.ok,d.rc);
    if(d.pk){ const t=d.pk[0]+d.pk[1]+d.pk[2]+d.pk[3]; $('ipk').innerHTML='Chất lượng đường truyền: <b>'+(t?Math.round(d.pk[0]*100/t):0)+'%</b> gói tốt · OK '+d.pk[0]+' · sai CRC '+d.pk[1]+' · timeout '+d.pk[2]+' · lỗi khác '+d.pk[3]; }
    if(d.ok){ $('fout').textContent=f(d.fout,2); $('fcmd').textContent=f(d.fcmd,2); $('iout').textContent=f(d.iout,2);
      $('vout').textContent=f(d.vout,1); $('vdc').textContent=f(d.vdc,1); $('load').textContent=f(d.load,0);
      $('ikwh').textContent=f(d.kwh,C.brands[C.inv.brand].pk==8?2:1); $('irunh').textContent=f(d.runh,0); $('ionh').textContent=f(d.onh,0); $('istarts').textContent=f(d.starts,0);
      document.querySelectorAll('.xf').forEach(e=>e.style.display=C.brands[C.inv.brand].pk==2?'':'none');
      document.querySelectorAll('.xfc').forEach(e=>e.style.display=C.brands[C.inv.brand].pk==8?'':'none');
      document.querySelectorAll('.xjog').forEach(e=>e.style.display=[1,7,8,9,10].includes(C.brands[C.inv.brand].pk)?'':'none');
      document.querySelectorAll('.xp').forEach(e=>e.style.display=C.brands[C.inv.brand].pk==2?'':'none');
      if(C.brands[C.inv.brand].pk==8){ $('loadlbl').textContent='Công suất motor (W)'; $('load').textContent=(d.kwh==null||isNaN(d.kwh))?'--':Math.round(d.kwh*1000); }
      else $('loadlbl').textContent='Tải motor (%)';
      $('iout').previousElementSibling.textContent=C.brands[C.inv.brand].pk==9?'Dòng ra (% định mức)':'Dòng ra (A)';
      $('vout').previousElementSibling.textContent=C.brands[C.inv.brand].pk==9?'Áp ra (% định mức)':'Áp ra (V)';
      if([1,7,8,9,10].includes(C.brands[C.inv.brand].pk) && $('jogcur').textContent=='--') setTimeout(jogLoad,1500);
      const pk=C.brands[C.inv.brand].pk;
      if(pk==2){ const c=d.err&0xFF, e=look(T_FUJI,c), nm=(e&&!e.none)?e.abbr:'không có', alm=(d.status>>11)&1;   // Fuji: M16 = lỗi GẦN NHẤT (lịch sử), M14 bit11 = đang báo lỗi
        $('err').innerHTML=alm?'<span class="bad">'+nm+'</span>':'Không <small style="font-weight:400;color:#6b7280">(gần nhất: '+nm+')</small>'; }
      else if(pk==8){ $('err').innerHTML=d.err?'<span class="bad">'+d.err.toString(16).toUpperCase()+'h</span>'+fcBits(d.err,FC_ALM):'Không'; }
      else $('err').textContent=d.err;
      if(pk==8) $('sts').innerHTML=d.status.toString(16).toUpperCase().padStart(4,'0')+'h'+fcBits(d.status,FC_STW)+
        (!(d.status&4)&&(d.status&3)?'<br><span class="bad">bit2 = 0: đang COAST – biến tần không nhận lệnh chạy. Chân 27 cần 24 V (nối 12–27), hoặc 502 = [1] Serial port</span>':''); else $('sts').textContent=d.status.toString(2);
      const run=Math.abs(d.fout)>0.05, pkS=C.brands[C.inv.brand].pk;
      const rev=d.fout<0 || (pkS==1 && ((d.status>>3)&3)>=2) || (pkS==7 && run && !((d.status>>1)&1)) || (pkS==9 && ((d.status>>9)&1)) || (pkS==10 && run && !((d.status>>3)&1));   // PF525 2100H bit3 = quay thuận   // Toshiba FD01 bit9 = nghịch   // PowerFlex d006 bit1 = thuận          // Delta 2101H bit3-4: 10 = thuận→nghịch, 11 = nghịch
      const jg=d.jog || (pkS==1 && ((d.status>>2)&1)) || (pkS==9 && ((d.status>>8)&1));                 // Delta 2101H bit2 = đang jog
      $('state').textContent=jg&&run?(rev?'ĐANG CHẠY JOG NGHỊCH':'ĐANG CHẠY JOG THUẬN'):run?(rev?'ĐANG CHẠY NGHỊCH':'ĐANG CHẠY THUẬN'):'Đang dừng'; $('state').className=(jg&&run)?'warn':(run?'ok':'');
    }
    $('imsg').textContent=d.msg;
  }catch(e){ $('iconn').innerHTML='<span class="bad" style="font-size:13px">● mất WiFi</span>'; } finally{ pollBusy=false; }
}
function draw(){
  const c=$('chart'), g=c.getContext('2d'), W=c.width, H=c.height; g.clearRect(0,0,W,H);
  g.strokeStyle='#e5e7eb'; g.lineWidth=1; for(let k=1;k<4;k++){ g.beginPath(); g.moveTo(0,H*k/4); g.lineTo(W,H*k/4); g.stroke(); }
  const line=(idx,col)=>{ const mx=Math.max(1,...hist.map(p=>p[idx]))*1.1; g.strokeStyle=col; g.lineWidth=2; g.beginPath();
    hist.forEach((p,i)=>{ const x=i*(W-1)/59, y=H-4-(p[idx]/mx)*(H-12); i?g.lineTo(x,y):g.moveTo(x,y); }); g.stroke();
    g.fillStyle=col; g.font='12px sans-serif'; g.fillText('max '+mx.toFixed(1),idx?W-70:4,12); };
  if(hist.length){ line(0,'#2563eb'); line(1,'#dc2626'); }
}
async function cmd(c){ await J('/api/cmd?c='+c); pollInv(); }
async function setHz(){ let v=parseFloat($('hz').value)||0; v=Math.max(0,Math.min(v,parseFloat($('hzs').max)));
  v=Math.round(v*100)/100; $('hz').value=v; $('hzs').value=v; $('hzv').textContent=v.toFixed(1);
  await J('/api/freq?hz='+v); pollInv(); }
function quickHz(v){ $('hz').value=v; setHz(); }
function stepHz(d){ $('hz').value=(parseFloat($('hz').value)||0)+d; setHz(); }

// ---------- thông số theo mã ----------
const FUJI={F:0,E:1,C:2,P:3,H:4,A:5,O:6,S:7,M:8,R:0x0A,J:0x0D,Y:0x0E,W:0x0F,X:0x10,Z:0x11,B:0x12,D:0x13};
function parAddr(){
  const k=C.brands[C.inv.brand].pk; let s=$('pcode').value.trim().toUpperCase().replace(/\s/g,''); let m, a=null, wide=false, idx=0;
  if(k==1){ m=s.match(/^(PR\.?|P)?0*(\d+)$/); if(m) a=parseInt(m[2],10); }
  else if(k==2){ m=s.match(/^([A-Z])0*(\d+)$/); if(m&&FUJI[m[1]]!==undefined) a=(FUJI[m[1]]<<8)|parseInt(m[2],10); }
  else if(k==3){ m=s.replace(/^0X/,'').replace(/H$/,''); if(/^[0-9A-F]+$/.test(m)) a=parseInt(m,16); }
  else if(k==4){ m=s.match(/^(PR\.?|P)?0*(\d+)$/); if(m) a=999+parseInt(m[2],10); }
  else if(k==5){ m=s.match(/^(\d+)$/); if(m){ a=parseInt(m[1],10)*10-1; wide=true; } }
  else if(k==7){ m=s.match(/^[DPA]?0*(\d+)$/); if(m) a=parseInt(m[1],10); }
  else if(k==8){ m=s.match(/^(\d+)(\[(\d+)\])?$/); if(m){ a=parseInt(m[1],10); idx=m[3]?parseInt(m[3],10):0; } }
  else if(k==6){ m=s.match(/^(\d+)-(\d+)$/); const pn=m?parseInt(m[1],10)*100+parseInt(m[2],10):(/^\d+$/.test(s)?parseInt(s,10):NaN); if(!isNaN(pn)){ a=pn*10-1; wide=true; } }
  else { a=hexdec(s); }
  return a===null||isNaN(a)?null:{a,wide,idx};
}
function hexdec(s){ if(s.endsWith('H')) return parseInt(s.slice(0,-1),16); if(s.startsWith('0X')) return parseInt(s.slice(2),16); return parseInt(s,10); }
const hx=a=>a.toString(16).toUpperCase().padStart(4,'0')+'H';
async function parRd(){
  const p=parAddr(); if(!p){ $('pres').innerHTML='<span class="bad">Mã không hợp lệ cho hãng này</span>'; return; }
  const d=await J('/api/rd?t=inv&a='+p.a+'&n='+(p.wide?2:1)+'&i='+(p.idx||0));
  if(!d.ok){ $('pres').innerHTML='Địa chỉ '+p.a+' ('+hx(p.a)+'): <span class="bad">'+d.rc+'</span>'; return; }
  const v=d.fc?d.v[0]:(p.wide?((d.v[0]<<16)|d.v[1]):d.v[0]);
  if(d.fc){ $('pres').innerHTML='Thông số '+p.a+(p.idx?'['+p.idx+']':'')+' → <b style="font-size:18px">'+v+'</b> (hex '+(v>>>0).toString(16).toUpperCase()+')<br>Số thô: nhân theo conversion index trong bảng thông số manual (vd 205 index -3: 50000 = 50.000 Hz).'; return; }
  $('pres').innerHTML='Địa chỉ gửi '+p.a+' ('+hx(p.a)+') → <b style="font-size:18px">'+v+'</b> (hex '+(v>>>0).toString(16).toUpperCase()+')<br>Giá trị thô: chia theo đơn vị trong manual.';
}
async function parWr(){
  const p=parAddr(), v=parseInt($('pval').value);
  if(!p||isNaN(v)){ alert('Mã hoặc giá trị không hợp lệ'); return; }
  if(!confirm('Ghi '+v+' vào '+$('pcode').value+' (địa chỉ '+hx(p.a)+')?')) return;
  const d=await J('/api/wr?t=inv&a='+p.a+'&v='+v+'&w='+(p.wide?1:0)+'&i='+(p.idx||0));
  $('pres').innerHTML='Ghi: <span class="'+(d.ok?'ok':'bad')+'">'+d.rc+'</span>';
}


// ---------- sao lưu / khôi phục ----------
let bkTimer=null;
async function bkList(){
  const d=await J('/api/bk/list');
  if(!d.fs){ $('bklist').innerHTML='<div class="bad">Chưa có bộ nhớ file. Arduino IDE: Tools → Partition Scheme → chọn loại có SPIFFS/LittleFS rồi nạp lại.</div>'; return; }
  if(!d.files.length){ $('bklist').innerHTML='<div class="note">Chưa có bản sao lưu.</div>'; return; }
  $('bklist').innerHTML=d.files.map(x=>{ const n=encodeURIComponent(x.name), same=x.bi==C.inv.brand;
    return '<div class="dev" style="flex-wrap:wrap"><div style="flex:1;min-width:150px"><b>'+x.name+'</b><br><span>'+x.brand+' · '+x.n+' thông số · '+x.kb+' KB'+(same?'':' · <span class="bad">khác hãng đang chọn</span>')+'</span></div>'+
     '<div style="display:flex;gap:4px;flex-wrap:wrap">'+
     '<button style="background:#7c3aed" onclick="bkView(\''+x.name+'\')">Xem</button>'+
     '<button style="background:#2563eb" onclick="bkStart(\'compare\',\''+x.name+'\')">So sánh</button>'+
     '<button style="background:#b45309" onclick="bkStart(\'restore\',\''+x.name+'\')">Khôi phục</button>'+
     '<a href="/api/bk/dl?name='+n+'" download="'+x.name+'.csv"><button style="background:#475569">Tải về</button></a>'+
     '<button onclick="bkDel(\''+x.name+'\')">Xoá</button></div></div>'; }).join('');
}
let BKV=[];
async function bkView(name){
  $('bkview').innerHTML='<div class="note">Đang mở...</div>';
  const t=await (await fetch('/api/bk/dl?name='+encodeURIComponent(name))).text();
  const L=t.split(/\r?\n/); const head=(L[0]||'').split(',');
  BKV=L.slice(2).filter(x=>x.trim()).map(x=>x.split(','));
  $('bkview').innerHTML='<h2 style="margin-top:10px">'+name+' · '+(head[2]||'')+' · '+BKV.length+' thông số</h2>'+
    '<div class="row"><input id="bkq" placeholder="Lọc theo mã (vd P0, F0, H30, 1-20)" oninput="bkFilter()"><button style="flex:0 0 70px" onclick="$(\'bkview\').innerHTML=\'\'">Đóng</button></div>'+
    '<div id="bkvt" style="font-size:13px;max-height:360px;overflow:auto"></div>'+
    '<div class="note">Giá trị là số thô đọc từ thanh ghi. Thông số có số lẻ (vd tần số, thời gian) thì biến tần gửi dạng số nguyên: 6000 có thể là 60.00 Hz. Đối chiếu với màn hình biến tần để biết số chữ số lẻ.</div>';
  bkFilter();
}
function bkFilter(){
  const q=($('bkq').value||'').trim().toUpperCase();
  const r=BKV.filter(x=>!q||x[0].toUpperCase().startsWith(q)||x[0].toUpperCase().includes(q));
  $('bkvt').innerHTML='<table><tr><th>Mã</th><th>Địa chỉ</th><th>Giá trị</th></tr>'+
    r.map(x=>'<tr><td><b>'+x[0]+'</b></td><td>'+hx(parseInt(x[1],10))+'</td><td>'+x[2]+'</td></tr>').join('')+'</table>';
}
async function bkStart(type,name){
  if(type=='backup'){ name=$('bkname').value.trim(); if(!name){ alert('Nhập tên bản sao lưu'); return; } }
  const all=type=='restore'&&$('bkall').checked;
  if(type=='restore'&&!confirm('Ghi thông số từ "'+name+'" vào biến tần đang kết nối?\n\n- Biến tần phải DỪNG\n- Chỉ ghi thông số khác\n'+(all?'- TOÀN BỘ: ghi cả thông số truyền thông / khoá ở cuối. Nếu ID hoặc baud trong file khác máy hiện tại, sau khi xong tool sẽ MẤT KẾT NỐI -> cài lại ID/baud trong tool':'- Giữ nguyên thông số truyền thông'))) return;
  const d=await J('/api/bk/start?type='+type+'&name='+encodeURIComponent(name)+(all?'&all=1':''));
  if(!d.ok){ alert(d.err); return; }
  $('bkdiff').innerHTML=''; if(bkTimer) clearInterval(bkTimer); bkTimer=setInterval(bkPoll,700); bkPoll();
}
async function bkPoll(){
  const d=await J('/api/bk/status');
  const t={1:'Sao lưu',2:'So sánh',3:'Khôi phục'}[d.type]||'';
  if(d.on){ const pc=d.total?Math.round(d.i*100/d.total):0;
    $('bkprog').innerHTML='<b>'+t+': '+pc+'%</b> ('+d.i+' / '+d.total+') · '+(d.type==1?'đọc được '+d.ok:'khác '+d.diff+' · lỗi '+d.fail)+
      '<div style="background:#e5e7eb;border-radius:6px;height:8px;margin-top:4px"><div style="background:#0f766e;height:8px;border-radius:6px;width:'+pc+'%"></div></div>';
  } else { $('bkprog').innerHTML='<b>'+d.msg+'</b>'; clearInterval(bkTimer); bkTimer=null; bkList();
    if(view=='inv'&&!timer){ timer=setInterval(pollInv,1000); } await fetch('/api/mode?m=i'); }
  $('bkdiff').innerHTML=d.diffs.length?'<table>'+d.diffs.map(x=>'<tr><td>'+x+'</td></tr>').join('')+'</table>'+(d.diffs.length>=40?'<div class="note">(chỉ hiện 40 dòng đầu)</div>':''):'';
}
async function bkDel(n){ if(confirm('Xoá bản sao lưu "'+n+'"?')){ await fetch('/api/bk/del?name='+encodeURIComponent(n)); bkList(); } }
async function bkUpload(){
  const f=$('bkfile').files[0]; if(!f){ alert('Chọn file .csv'); return; }
  const fd=new FormData(); fd.append('file',f,f.name);
  await fetch('/api/bk/upload',{method:'POST',body:fd}); $('bkfile').value=''; bkList();
}


// ---------- chẩn đoán lỗi ----------
const CAT={
 oc:{t:'Quá dòng',c:['Tăng/giảm tốc quá nhanh so với tải','Ngắn mạch hoặc chạm đất ở cáp/motor','Motor bị kẹt cơ khí, tải tăng đột ngột','Bù mô-men (torque boost) đặt quá cao','Biến tần nhỏ so với motor'],k:['Tháo cáp motor khỏi U V W, đo cách điện cáp + motor bằng megger 500 V (≥ 1 MΩ)','Đo điện trở 3 cuộn dây motor, phải gần bằng nhau','Quay tay trục motor xem có kẹt','Tăng thời gian tăng tốc / giảm tốc','Chạy thử không tải ở tần số thấp']},
 ov:{t:'Quá áp DC bus',c:['Giảm tốc quá nhanh, tải quán tính lớn đẩy năng lượng về','Tải kéo motor chạy nhanh hơn (cẩu, quạt bị gió)','Điện áp lưới cao hoặc có xung','Thiếu / hỏng điện trở xả (hãm)'],k:['Tăng thời gian giảm tốc','Đo điện áp 3 pha đầu vào','Kiểm tra điện trở hãm và dây nối (nếu có)','Bật chức năng chống quá áp khi giảm tốc nếu biến tần có']},
 lv:{t:'Thấp áp',c:['Sụt áp hoặc mất pha lưới','CB / contactor / cầu đấu đầu vào lỏng','Nguồn yếu khi motor khởi động','Tụ DC bus yếu hoặc mạch nạp mềm lỗi'],k:['Đo điện áp 3 pha đầu vào khi đang chạy có tải','Siết lại cầu đấu R S T, kiểm tra CB, cầu chì','So áp DC bus đọc được với áp lưới × 1.41']},
 oh:{t:'Quá nhiệt',c:['Quạt làm mát hỏng hoặc yếu','Tản nhiệt bám bụi, tủ kém thông gió','Nhiệt độ môi trường cao','Tần số sóng mang đặt cao','Tải nặng kéo dài'],k:['Kiểm tra quạt có quay','Vệ sinh lá tản nhiệt','Kiểm tra quạt hút / lọc gió của tủ','Giảm tần số sóng mang','Với lỗi nhiệt motor (PTC): kiểm tra quạt motor, dây cảm biến']},
 ol:{t:'Quá tải / quá mô-men',c:['Tải nặng hơn định mức trong thời gian dài','Cài dòng định mức motor sai','Cơ khí kẹt, bạc đạn hỏng, đai căng quá','Chạy tần số thấp lâu với motor tự làm mát'],k:['So dòng ra đang đo với dòng định mức trên tem motor','Kiểm tra thông số dòng motor và bảo vệ nhiệt trong biến tần','Kiểm tra cơ khí, bạc đạn, đai','Cân nhắc biến tần / motor lớn hơn']},
 gf:{t:'Chạm đất',c:['Cách điện cáp motor hoặc cuộn dây motor bị giảm','Ẩm, nước vào hộp đấu dây motor','Cáp quá dài, dòng rò lớn'],k:['Tháo cáp khỏi U V W, đo cách điện từng pha so với đất bằng megger 500 V','Kiểm tra hộp đấu dây motor','Nếu cách điện tốt mà vẫn lỗi: có thể hỏng module IGBT']},
 ph:{t:'Mất pha',c:['Mất pha nguồn vào (cầu chì, CB, dây lỏng)','Mất pha đầu ra (dây motor đứt / lỏng, contactor đầu ra)','Mất cân bằng áp lưới'],k:['Đo áp R-S, S-T, T-R đầu vào','Đo thông mạch U V W tới motor','Kiểm tra tiếp điểm contactor đầu ra (nếu có)']},
 ef:{t:'Lỗi ngoài (tín hiệu từ ngõ vào)',c:['Ngõ vào lỗi ngoài / dừng khẩn tác động','Rơ le nhiệt ngoài, công tắc an toàn tác động','Dây ngõ vào đứt (loại thường đóng)'],k:['Xem ngõ vào nào cài chức năng lỗi ngoài (EF, OH2, E.OHT...)','Kiểm tra thiết bị nối vào ngõ đó (rơ le nhiệt, nút dừng khẩn)','Đo tín hiệu ngõ vào']},
 com:{t:'Lỗi truyền thông',c:['Mất kết nối RS-485 / option / keypad','Hết thời gian chờ lệnh từ master','Nhiễu trên dây truyền thông'],k:['Kiểm tra dây A/B, GND chung, điện trở đầu cuối','Kiểm tra cài đặt thời gian chờ mất truyền thông','Đi dây truyền thông xa cáp động lực']},
 hw:{t:'Lỗi phần cứng / bộ nhớ',c:['Nhiễu mạnh làm lỗi CPU / EEPROM','Hỏng mạch điều khiển hoặc mạch công suất','Nguồn điều khiển không ổn định'],k:['Tắt nguồn, chờ đèn CHARGE tắt, bật lại','Kiểm tra nối đất biến tần và chống nhiễu','Lỗi lặp lại: gửi bảo hành / sửa chữa']},
 br:{t:'Lỗi mạch hãm',c:['Điện trở hãm quá nhiệt (hãm quá thường xuyên)','Transistor hãm hỏng','Đấu nhầm / chập điện trở hãm'],k:['Đo giá trị điện trở hãm','Kiểm tra dây điện trở hãm','Tăng thời gian giảm tốc']},
 ot:{t:'Lỗi khác',c:['Xem tên lỗi và tra manual của hãng'],k:['Tra mục Troubleshooting trong manual theo mã lỗi']}
};
const T_DELTA={1:['oc','oc','Quá dòng'],2:['ov','ov','Quá áp'],3:['oH','oh','Quá nhiệt'],4:['oL','ol','Quá tải biến tần'],5:['oL1','ol','Quá tải motor'],6:['EF','ef','Lỗi ngoài'],7:['cF1','hw','Lỗi CPU'],8:['cF3','hw','Lỗi CPU / mạch analog'],9:['HPF','hw','Lỗi bảo vệ phần cứng'],10:['ocA','oc','Quá dòng khi tăng tốc'],11:['ocd','oc','Quá dòng khi giảm tốc'],12:['ocn','oc','Quá dòng khi chạy ổn định'],13:['GF','gf','Chạm đất'],14:['Lv','lv','Thấp áp'],16:['cF2','hw','Lỗi CPU 2'],17:['bb','ef','Base block (khoá ngõ ra từ ngõ vào)'],18:['oL2','ol','Quá tải (quá mô-men)'],19:['cFA','ot','Lỗi tự động tăng/giảm tốc'],20:['codE','hw','Bảo vệ phần mềm']};
const T_FUJI={1:['OC1','oc','Quá dòng khi tăng tốc'],2:['OC2','oc','Quá dòng khi giảm tốc'],3:['OC3','oc','Quá dòng khi chạy ổn định'],5:['EF','gf','Chạm đất'],6:['OU1','ov','Quá áp khi tăng tốc'],7:['OU2','ov','Quá áp khi giảm tốc'],8:['OU3','ov','Quá áp khi chạy ổn định'],10:['LU','lv','Thấp áp DC'],11:['Lin','ph','Mất pha nguồn vào'],14:['FUS','hw','Đứt cầu chì DC'],16:['Er7','ot','Lỗi dây ngõ ra / tuning'],17:['OH1','oh','Quá nhiệt tản nhiệt'],18:['OH2','ef','Lỗi ngoài (báo nhiệt ngoài)'],19:['OH3','oh','Quá nhiệt bên trong'],22:['dbH','br','Quá nhiệt điện trở hãm'],23:['OL1','ol','Quá tải motor 1'],24:['OL2','ol','Quá tải motor 2'],25:['OLU','ol','Quá tải biến tần'],27:['OS','ot','Quá tốc'],28:['Pg','ot','Đứt dây encoder'],31:['Er1','hw','Lỗi bộ nhớ'],32:['Er2','com','Lỗi keypad'],33:['Er3','hw','Lỗi CPU'],34:['Er4','com','Lỗi truyền thông option'],35:['Er5','hw','Lỗi option'],36:['Er6','ot','Lỗi thao tác'],37:['Er7','ot','Lỗi dây ngõ ra / tuning'],38:['Er8','com','Lỗi truyền thông RS-485']};
const T_YAS={2:['Uv1','lv','Thấp áp DC'],3:['Uv2','lv','Thấp áp nguồn điều khiển'],4:['Uv3','hw','Lỗi mạch nạp mềm'],5:['SC','oc','Ngắn mạch / hỏng IGBT'],6:['GF','gf','Chạm đất'],7:['oC','oc','Quá dòng'],8:['ov','ov','Quá áp DC'],9:['oH','oh','Quá nhiệt tản nhiệt'],10:['oH1','oh','Quá nhiệt tản nhiệt'],11:['oL1','ol','Quá tải motor'],12:['oL2','ol','Quá tải biến tần'],13:['oL3','ol','Quá mô-men 1'],14:['oL4','ol','Quá mô-men 2'],15:['rr','br','Lỗi transistor hãm'],16:['rH','br','Quá nhiệt điện trở hãm'],17:['EF3','ef','Lỗi ngoài S3'],18:['EF4','ef','Lỗi ngoài S4'],19:['EF5','ef','Lỗi ngoài S5'],20:['EF6','ef','Lỗi ngoài S6'],21:['EF7','ef','Lỗi ngoài S7'],22:['EF8','ef','Lỗi ngoài S8'],29:['oH3','oh','Quá nhiệt motor (PTC)'],30:['oPr','com','Mất kết nối keypad'],31:['Err','hw','Lỗi ghi EEPROM'],32:['oH4','oh','Quá nhiệt motor 2 (PTC)'],33:['CE','com','Lỗi truyền thông Modbus'],34:['bUS','com','Lỗi truyền thông option'],37:['CF','hw','Lỗi điều khiển'],39:['EF0','ef','Lỗi ngoài từ option'],40:['FbL','ot','Mất phản hồi PID'],41:['UL3','ol','Non tải 1'],42:['UL4','ol','Non tải 2'],54:['LF2','ph','Mất cân bằng dòng ra'],55:['Sto','ot','Mất đồng bộ (motor PM)'],56:['PGo','ot','Mất tín hiệu PG'],59:['SEr','ot','Tìm tốc độ thất bại nhiều lần']};
const B_YAS={0:['oC/GF','oc','Quá dòng / chạm đất'],1:['ov','ov','Quá áp'],2:['oL2','ol','Quá tải biến tần'],3:['oH1/oH2','oh','Quá nhiệt'],4:['rr/rH','br','Lỗi mạch hãm'],6:['FbL/FbH','ot','Lỗi phản hồi PID'],7:['EF0-6','ef','Lỗi ngoài'],8:['CPF','hw','Lỗi phần cứng'],9:['oL1/oL3/oL4/UL3/UL4','ol','Quá tải motor / quá mô-men'],13:['LF/PF','ph','Mất pha ra / vào'],14:['CE/bUS','com','Lỗi truyền thông'],15:['oPr','com','Mất kết nối keypad']};
const T_MIT={0x10:['E.OC1','oc','Quá dòng khi tăng tốc'],0x11:['E.OC2','oc','Quá dòng khi chạy ổn định'],0x12:['E.OC3','oc','Quá dòng khi giảm tốc / dừng'],0x20:['E.OV1','ov','Quá áp tái sinh khi tăng tốc'],0x21:['E.OV2','ov','Quá áp tái sinh khi chạy ổn định'],0x22:['E.OV3','ov','Quá áp tái sinh khi giảm tốc / dừng'],0x30:['E.THT','ol','Quá tải biến tần (nhiệt điện tử)'],0x31:['E.THM','ol','Quá tải motor (nhiệt điện tử)'],0x40:['E.FIN','oh','Quá nhiệt tản nhiệt'],0x52:['E.ILF','ph','Mất pha nguồn vào'],0x60:['E.OLT','ol','Dừng do chống kẹt (giới hạn dòng)'],0x61:['E.SOT','ot','Mất đồng bộ'],0x70:['E.BE','br','Lỗi transistor hãm / mạch trong'],0x80:['E.GF','gf','Chạm đất đầu ra'],0x81:['E.LF','ph','Mất pha đầu ra'],0x90:['E.OHT','ef','Rơ le nhiệt ngoài tác động'],0x91:['E.PTC','oh','Nhiệt điện trở PTC tác động'],0xB0:['E.PE','hw','Lỗi bộ nhớ thông số'],0xB1:['E.PUE','com','Mất kết nối PU'],0xB2:['E.RET','ot','Vượt số lần tự khởi động lại'],0xC0:['E.CPU','hw','Lỗi CPU'],0xC4:['E.CDO','ol','Vượt ngưỡng dòng phát hiện'],0xC5:['E.IOH','oh','Quá nhiệt mạch nạp (inrush)'],0xC7:['E.AIE','ot','Lỗi ngõ vào analog'],0xC9:['E.SAF','hw','Lỗi mạch an toàn'],0xD0:['E.OS','ot','Quá tốc'],0xE6:['E.PID','ot','Lỗi tín hiệu PID'],0xF5:['E.5','hw','Lỗi CPU']};
// PowerFlex 4: mã lỗi F__ (theo User Manual 22A-UM001, chưa đối chiếu trong file đã gửi)
const T_PF4={2:['F2 Auxiliary In','ef','Ngõ vào lỗi ngoài (Aux) tác động'],3:['F3 Power Loss','lv','Mất nguồn / DC bus tụt'],4:['F4 UnderVoltage','lv','Thấp áp DC bus'],5:['F5 OverVoltage','ov','Quá áp DC bus (giảm tốc quá nhanh)'],6:['F6 Motor Stalled','ol','Motor bị kẹt'],7:['F7 Motor Overload','ol','Quá tải motor (nhiệt điện tử)'],8:['F8 Heatsink OvrTmp','oh','Quá nhiệt tản nhiệt'],12:['F12 HW OverCurrent','oc','Quá dòng phần cứng'],13:['F13 Ground Fault','gf','Chạm đất đầu ra'],33:['F33 Auto Rstrt Tries','ot','Vượt số lần tự khởi động lại'],38:['F38 Phase U to Gnd','gf','Pha U chạm đất'],39:['F39 Phase V to Gnd','gf','Pha V chạm đất'],40:['F40 Phase W to Gnd','gf','Pha W chạm đất'],41:['F41 Phase UV Short','oc','Chập pha U-V'],42:['F42 Phase UW Short','oc','Chập pha U-W'],43:['F43 Phase VW Short','oc','Chập pha V-W'],48:['F48 Params Defaulted','hw','Thông số bị trả về mặc định'],63:['F63 SW OverCurrent','oc','Quá dòng phần mềm'],64:['F64 Drive Overload','ol','Quá tải biến tần'],70:['F70 Power Unit','hw','Lỗi khối công suất'],71:['F71 Net Loss','com','Mất kết nối mạng'],81:['F81 Comm Loss','com','Mất truyền thông RS485 (A105/A106)'],100:['F100 Parameter Checksum','hw','Lỗi bộ nhớ thông số'],122:['F122 I/O Board Fail','hw','Lỗi bo I/O']};
const B_FC={0:['Brake check','br','Kiểm tra hãm'],1:['Pwr card temp','oh','Quá nhiệt card công suất'],2:['Earth fault','gf','Chạm đất'],3:['Ctrl card temp','oh','Quá nhiệt card điều khiển'],4:['Ctrl word TO','com','Hết thời gian chờ control word'],5:['Over current','oc','Quá dòng'],6:['Torque limit','ol','Chạm giới hạn mô-men'],7:['Motor Th over','oh','Quá nhiệt motor (thermistor)'],8:['Motor ETR over','ol','Quá tải motor (ETR)'],9:['Inverter overld','ol','Quá tải biến tần'],10:['DC under volt','lv','Thấp áp DC'],11:['DC over volt','ov','Quá áp DC'],12:['Short circuit','oc','Ngắn mạch đầu ra'],13:['Inrush fault','hw','Lỗi nạp mềm'],14:['Mains ph loss','ph','Mất pha nguồn'],15:['AMA not OK','ot','Tự dò motor (AMA) không đạt'],26:['Brake resistor','br','Điện trở hãm'],27:['Brake IGBT','br','IGBT hãm'],28:['Option change','hw','Thay đổi option'],29:['Drive initialized','ot','Biến tần đã khởi tạo về mặc định'],30:['Safe stop','ef','Dừng an toàn (Safe stop)']};

let D=null;
function item(abbr,cat,desc,extra){ const C2=CAT[cat]||CAT.ot; return {abbr,cat,desc,extra:extra||''}; }
function look(T,code){ if(code===null||code===undefined) return null; if(code==0) return {none:1}; const e=T[code]; return e?item(e[0],e[1],e[2]):item('Mã '+code,'ot','Chưa có trong bảng của tool - tra manual'); }
function bitsOf(T,v,n){ const r=[]; if(v===null||v===undefined) return r; for(let b=0;b<n;b++){ if((v>>>b)&1){ const e=T[b]; r.push(e?item(e[0],e[1],e[2],'bit '+b):item('bit '+b,'ot','Bit chưa có trong bảng - tra manual')); } } return r; }
function liClass(x){ return x.none?'<span class="ok">Không có lỗi</span>':'<b class="bad">'+x.abbr+'</b> – '+x.desc+' <span class="pill">'+(CAT[x.cat]||CAT.ot).t+'</span>'+(x.extra?' <span class="note">('+x.extra+')</span>':''); }

async function diagRun(){
  $('dinfo').textContent='Đang đọc...';
  const d=await J('/api/diag'); D=d;
  conn('dconn',d.ok,d.rc);
  $('dinfo').innerHTML='Biến tần: <b>'+(d.brand||'?')+'</b> · ID '+(d.id||'?')+(d.ok?'':' · <span class="bad">'+d.rc+'</span>');
  if(!d.ok){ $('dcur').innerHTML='<div class="bad">Không đọc được biến tần.</div>'; $('dhist').innerHTML='--';
    $('dlive').innerHTML='<ul><li>Kiểm tra dây A/B, GND chung, Slave ID, baud, khung truyền</li><li>Chưa biết cài đặt: dùng <b>Dò tìm thiết bị</b></li><li>Biến tần đang báo lỗi vẫn trả lời Modbus bình thường; nếu không trả lời là do kết nối</li></ul>';
    $('dhelp').innerHTML='--'; return; }
  const r=d.r||{}, k=d.k; let cur=[], hist=[], warn=[];
  if(k==1){ const c=look(T_DELTA,r.cur); if(c) cur.push(c); (r.h||[]).forEach((x,i)=>{ const e=look(T_DELTA,x); if(e) hist.push([i==0?'P73 (gần nhất)':'P7'+(3+i),e]); }); }
  else if(k==2){ (r.h||[]).forEach((x,i)=>{ const e=look(T_FUJI,x===null?null:(x&0xFF)); if(e) hist.push([i==0?'M16 (gần nhất)':'M1'+(6+i),e]); });
    cur.push({info:'Fuji: dòng đầu lịch sử (M16) là lỗi gần nhất. Xem màn hình keypad để biết biến tần có đang ở trạng thái lỗi không.'}); }
  else if(k==3){ const fl=r.st!=null&&((r.st>>3)&1); cur=bitsOf(B_YAS,r.bits,16); if(!cur.length) cur.push(fl?item('Fault','ot','Biến tần báo lỗi (0020H bit 3)'):{none:1});
    (r.h||[]).forEach((x,i)=>{ const e=look(T_YAS,x); if(e) hist.push([i==0?'Lỗi hiện tại (0080H)':'Lỗi trước (0081H)',e]); });
    if(r.alm) warn.push(item('Mã '+r.alm,'ot','Cảnh báo (007FH) - tra bảng Alarm Register trong manual')); }
  else if(k==4){ const fl=r.st!=null&&((r.st>>7)&1); (r.h||[]).forEach((x,i)=>{ const e=look(T_MIT,x===null?null:(x&0xFF)); if(e) hist.push(['Lịch sử '+(i+1)+(i==0?' (gần nhất)':''),e]); });
    const last=hist.length?hist[0][1]:null; cur.push(fl&&last&&!last.none?last:(fl?item('ABC','ot','Biến tần đang báo lỗi'):{none:1})); }
  else if(k==5){ if(r.aw) cur.push(item('Alarm 0x'+(r.aw>>>0).toString(16).toUpperCase(),'ot','Alarm word (538) - tra bảng "alarm word" trong manual VLT 2800')); else cur.push({none:1});
    if(r.ww) warn.push(item('Warning 0x'+(r.ww>>>0).toString(16).toUpperCase(),'ot','Warning word (540) - tra manual')); }
  else if(k==6){ cur=bitsOf(B_FC,r.aw,32); if(!cur.length) cur.push({none:1}); warn=bitsOf(B_FC,r.ww,32); }
  else if(k==9){ const hx=c=>c.toString(16).toUpperCase().padStart(2,'0')+'H (= '+c+')';
    cur.push(r.cur?item('Mã '+hx(r.cur),'ot','Mã lỗi Toshiba FC90 – tra bảng trip code trong manual (vd 18H = err5 mất truyền thông)'):{none:1});
    (r.h||[]).forEach((x,i)=>{ if(x!==null) hist.push(['FE1'+i+(i==0?' (gần nhất)':''),x?item('Mã '+hx(x),'ot','Tra bảng trip code'):{none:1}]); }); }
  else if(k==7||k==10){ const fl=r.st!=null&&((r.st>>7)&1); (r.h||[]).forEach((x,i)=>{ const e=look(T_PF4,x); if(e) hist.push([(k==10?'b00':'d00')+(7+i)+(i==0?' (gần nhất)':''),e]); });
    const last=hist.length?hist[0][1]:null; cur.push(fl&&last&&!last.none?last:(fl?item('Fault','ot','Biến tần đang báo lỗi (2100h bit 7)'):{none:1})); }
  $('dcur').innerHTML='<ul>'+cur.map(x=>'<li>'+(x.info?'<span class="note">'+x.info+'</span>':liClass(x))+'</li>').join('')+'</ul>';
  $('dhist').innerHTML=(hist.length?'<table>'+hist.map(h=>'<tr><td style="white-space:nowrap">'+h[0]+'</td><td>'+liClass(h[1])+'</td></tr>').join('')+'</table>':'<div class="note">Hãng này không có lịch sử lỗi qua Modbus trong tool.</div>')+
    (warn.length?'<h2 style="margin-top:8px">Cảnh báo</h2><ul>'+warn.map(x=>'<li>'+liClass(x)+'</li>').join('')+'</ul>':'');
  // kiểm tra số liệu sống
  const L=[]; const v=d.vdc;
  if(v!==null){ const nom=v<450?(v<200?0:311):565; 
    if(nom==0) L.push(['bad','Áp DC bus '+v+' V rất thấp: mất nguồn / mất pha / tụ DC hỏng']);
    else if(v<nom*0.8) L.push(['bad','Áp DC bus '+v+' V thấp (bình thường ≈ '+nom+' V): kiểm tra áp lưới, mất pha, cầu đấu đầu vào']);
    else if(v>nom*1.2) L.push(['bad','Áp DC bus '+v+' V cao (bình thường ≈ '+nom+' V): giảm tốc nhanh / tải kéo / lưới cao']);
    else L.push(['ok','Áp DC bus '+v+' V bình thường (lớp '+(nom<400?'200':'400')+' V)']); }
  else L.push(['note','Hãng này không đọc áp DC bus']);
  if(d.fout!==null&&Math.abs(d.fout)>0.5&&d.iout!==null&&d.iout<0.05) L.push(['bad','Có tần số ra '+d.fout+' Hz nhưng dòng ≈ 0: dây motor hở, contactor đầu ra mở, hoặc hệ số dòng sai']);
  if(d.fout!==null&&d.fcmd!==null&&Math.abs(d.fout)>0.5&&Math.abs(Math.abs(d.fout)-Math.abs(d.fcmd))>2) L.push(['note','Tần số ra '+d.fout+' Hz khác tần số đặt '+d.fcmd+' Hz: đang tăng/giảm tốc, hoặc biến tần đang chống kẹt (giới hạn dòng)']);
  if(d.fout!==null&&d.fout<=0.5) L.push(['note','Biến tần đang dừng (tần số ra '+(d.fout||0)+' Hz)']);
  L.push(['ok','Truyền thông Modbus: OK']);
  $('dlive').innerHTML='<ul>'+L.map(x=>'<li class="'+x[0]+'">'+x[1]+'</li>').join('')+'</ul>';
  // hướng dẫn theo nhóm
  const cats=[...new Set([...cur,...hist.slice(0,1).map(h=>h[1]),...warn].filter(x=>x&&!x.none&&!x.info).map(x=>x.cat))];
  $('dhelp').innerHTML=cats.length?cats.map(c=>{ const C2=CAT[c]||CAT.ot; return '<div style="margin-bottom:10px"><b style="font-size:15px;color:#1d2433">'+C2.t+'</b><br><u>Nguyên nhân thường gặp</u><ul>'+C2.c.map(x=>'<li>'+x+'</li>').join('')+'</ul><u>Kiểm tra</u><ol>'+C2.k.map(x=>'<li>'+x+'</li>').join('')+'</ol></div>'; }).join(''):'<span class="ok">Không có lỗi cần xử lý.</span>';
}
function diagSave(){
  if(!D){ alert('Bấm Đọc & chẩn đoán trước'); return; }
  const txt=['BAO CAO CHAN DOAN - '+new Date().toLocaleString(),'Bien tan: '+D.brand+' ID '+D.id,'',
    'Tan so ra: '+D.fout+' Hz, dat: '+D.fcmd+' Hz, dong: '+D.iout+' A, ap ra: '+D.vout+' V, ap DC: '+D.vdc+' V','',
    '--- Loi hien tai ---',$('dcur').innerText,'','--- Kiem tra so lieu ---',$('dlive').innerText,'','--- Lich su ---',$('dhist').innerText,'','--- Huong dan ---',$('dhelp').innerText,'',
    'Du lieu tho: '+JSON.stringify(D.r)].join('\n');
  const a=document.createElement('a'); a.href=URL.createObjectURL(new Blob([txt],{type:'text/plain'}));
  a.download='chan_doan_'+(D.brand||'bt').replace(/[^A-Za-z0-9]/g,'_')+'_ID'+D.id+'.txt'; a.click();
}

// ---------- thanh ghi bất kỳ ----------
function rawBox(t,sch){
  return '<h2>Thanh ghi bất kỳ</h2><div class="grid"><div><label>Địa chỉ (2001H / 0x2001 / 8193)</label><input id="ra_'+t+'"></div>'+
  '<div><label>Số thanh ghi</label><input id="rn_'+t+'" type="number" value="1" min="1" max="20"></div></div>'+
  (sch?'<label><input type="checkbox" id="rm_'+t+'" checked>Số theo tài liệu (tự trừ 1)</label><label><input type="checkbox" id="rf_'+t+'">Function 04 (input register 3xxxx)</label>':'')+
  '<div class="grid" style="margin-top:6px"><button onclick="rawRd(\''+t+'\')">Đọc</button>'+
  '<div class="row"><input id="rv_'+t+'" placeholder="Giá trị"><button class="wr" style="flex:0 0 60px" onclick="rawWr(\''+t+'\')">Ghi</button></div></div><div id="rr_'+t+'"></div>';
}
function rawA(t){ let a=hexdec($('ra_'+t).value.trim().toUpperCase()); if(isNaN(a))return null; if($('rm_'+t)&&$('rm_'+t).checked)a--; return a; }
async function rawRd(t){
  const a=rawA(t); if(a===null){alert('Địa chỉ không hợp lệ');return;}
  const d=await J('/api/rd?t='+t+'&a='+a+'&n='+($('rn_'+t).value||1)+'&f='+($('rf_'+t)&&$('rf_'+t).checked?4:3));
  if(!d.ok){ $('rr_'+t).innerHTML='<div class="bad">'+d.rc+'</div>'; return; }
  $('rr_'+t).innerHTML='<table><tr><th>Địa chỉ gửi</th><th>Dec</th><th>Hex</th></tr>'+d.v.map((v,i)=>'<tr><td>'+(a+i)+' ('+hx(a+i)+')</td><td>'+v+'</td><td>'+v.toString(16).toUpperCase().padStart(4,'0')+'</td></tr>').join('')+'</table>';
}
async function rawWr(t){
  const a=rawA(t), v=parseInt($('rv_'+t).value);
  if(a===null||isNaN(v)||v<0||v>65535){alert('Địa chỉ/giá trị không hợp lệ (0..65535)');return;}
  if(!confirm('Ghi '+v+' vào '+hx(a)+'?'))return;
  const d=await J('/api/wr?t='+t+'&a='+a+'&v='+v+'&w=0');
  $('rr_'+t).innerHTML='<div class="'+(d.ok?'ok':'bad')+'">Ghi: '+d.rc+'</div>';
}

// ---------- đồng hồ ----------
async function pollPm(){
  try{ const d=await J('/api/pm'); conn('pconn',d.ok,d.rc);
    if(d.ok){ $('phz').textContent=f(d.hz,2); $('pvln').textContent=f(d.vln,1); $('pvll').textContent=f(d.vll,1);
      $('pia').textContent=f(d.ia,2); $('pkw').textContent=f(d.kw,3); $('ppf').textContent=f(d.pf,3);
      $('pi').textContent=f(d.i1,1)+' / '+f(d.i2,1)+' / '+f(d.i3,1);
      $('pvn').textContent=f(d.v1n,0)+' / '+f(d.v2n,0)+' / '+f(d.v3n,0);
      $('pvl').textContent=f(d.v12,0)+' / '+f(d.v23,0)+' / '+f(d.v31,0); $('pkwh').textContent=f(d.kwh,1);
      $('ppx').textContent=f(d.pa,2)+' / '+f(d.pb,2)+' / '+f(d.pc,2)+'  ·  '+f(d.kw,2); }
  }catch(e){ $('pconn').innerHTML='<span class="bad" style="font-size:13px">● mất WiFi</span>'; }
}

// ---------- dò tìm ----------
$('sbauds').innerHTML=BAUDS.map((b,i)=>'<label style="display:inline-block;margin-right:10px;font-size:15px;color:#1d2433"><input type="checkbox" id="sb'+i+'" '+(b==9600||b==19200?'checked':'')+'>'+b+'</label>').join('');
$('sfrs').innerHTML=FR.map((t,i)=>'<label style="display:inline-block;margin-right:10px;font-size:15px;color:#1d2433"><input type="checkbox" id="sf'+i+'" checked>'+t+'</label>').join('');
async function scanStart(){
  let bm=0,fm=0; BAUDS.forEach((b,i)=>{ if($('sb'+i).checked) bm|=1<<i; }); FR.forEach((t,i)=>{ if($('sf'+i).checked) fm|=1<<i; });
  if(!bm||!fm){ alert('Chọn ít nhất 1 baud và 1 khung'); return; }
  await fetch('/api/scan/start?bm='+bm+'&fm='+fm+'&from='+$('sfrom').value+'&to='+$('sto').value+'&sof='+($('ssof').checked?1:0));
  if(timer) clearInterval(timer); timer=setInterval(scanPoll,700); scanPoll();
}
async function scanStop(){ await fetch('/api/scan/stop'); scanPoll(); }
async function scanPoll(){
  const d=await J('/api/scan/status');
  $('sprog').innerHTML=(d.on?'Đang dò... ':'Đã dừng. ')+d.done+' / '+d.total+(d.on?' · '+d.baud+' '+FR[d.fr]+' · ID '+d.id:'');
  SCANF=d.found;
  $('sres').innerHTML=d.found.length?'<table><tr><th>ID</th><th>Baud</th><th>Khung</th><th>Hãng đọc được</th><th></th></tr>'+d.found.map((x,k)=>{
    const bn=(x.brands||[]).map(i=>C.brands[i].name).join(', ')||'<span style="color:#b91c1c">chưa nhận ra</span>';
    const b0=(x.brands&&x.brands.length)?x.brands[0]:-1;
    return '<tr><td><b>'+x.id+'</b></td><td>'+x.baud+'</td><td>'+FR[x.fr]+(x.exc?' (báo lỗi)':'')+'</td><td>'+bn+'</td><td><button style="padding:5px 8px;font-size:12px;width:auto" onclick="useFound('+k+')">Dùng</button></td></tr>'; }).join('')+'</table>':'<div class="note">Chưa tìm thấy thiết bị nào.</div>';
  if(!d.on&&timer&&view=='scan'){ clearInterval(timer); timer=null; }
}
let FD=null, SCANF=[];
// ---- trang 2 biến tần ----
function lsGet(k){ try{ return localStorage.getItem(k); }catch(e){ return null; } }
function lsSet(k,v){ try{ localStorage.setItem(k,v); }catch(e){} }
function dualOpts(){
  const L=C.devs.filter(d=>d.type==0), o='<option value="">-- chọn --</option>'+L.map(d=>'<option value="'+d.i+'">'+d.name+' · ID '+d.id+'</option>').join('');
  $('dselA').innerHTML=o; $('dselB').innerHTML=o;
  const a=lsGet('dualA'), b=lsGet('dualB'); if(a!==null) $('dselA').value=a; if(b!==null) $('dselB').value=b;
}
function dualQ(){ return 'd&a='+$('dselA').value+'&b='+$('dselB').value; }
async function dualSel(){ lsSet('dualA',$('dselA').value); lsSet('dualB',$('dselB').value); await fetch('/api/mode?m='+dualQ()); }
function dualCard(x){
  if(!x) return '<div class="note">Chưa chọn máy.</div>';
  const dv=C.devs.find(d=>d.i==x.i); if(!dv) return '<div class="note">Thiết bị không còn trong danh sách.</div>';
  const B=C.brands[dv.brand], run=Math.abs(x.fout)>0.05;
  let err=x.err;
  if(B.pk==2){ const e=look(T_FUJI,x.err&0xFF), nm=(e&&!e.none)?e.abbr:'không có'; err=((x.status>>11)&1)?'<span class="bad">'+nm+'</span>':'Không <small style="font-weight:400;color:#6b7280">(gần nhất: '+nm+')</small>'; }
  if(B.pk==8) err=x.err?'<span class="bad">'+x.err.toString(16).toUpperCase()+'h</span>'+fcBits(x.err,FC_ALM):'Không';
  const t=(l,v,oc)=>'<div class="kv"'+(oc?' onclick="'+oc+'" style="cursor:pointer"':'')+'><span>'+l+'</span><b>'+v+'</b></div>';
  return '<div class="note" style="margin:6px 0">'+B.name+' · ID '+dv.id+' · '+(x.ok?'<span class="ok">● đã kết nối</span>':'<span class="bad">● '+x.rc+'</span>')+'</div>'+
    '<div style="text-align:center;margin:4px 0"><span style="font-size:40px;font-weight:700">'+f(x.fout,2)+'</span> <span style="color:#6b7280">Hz ra</span><br><b class="'+(run?'ok':'')+'">'+(x.ok?(run?(x.fout<0?'ĐANG CHẠY NGHỊCH':'ĐANG CHẠY THUẬN'):'Đang dừng'):'--')+'</b></div>'+
    '<div class="grid">'+t('Tần số đặt (Hz)',f(x.fcmd,2))+t('Dòng ra (A)',f(x.iout,2))+
    t('Tải motor (%)',f(x.load,0))+
    t('Công suất motor (kW)',f(x.kwh,1))+t('Áp DC bus (V)',f(x.vdc,1))+t('Áp ra (V)',f(x.vout,1))+t('Mã lỗi',err)+'</div>';
}
let dualBusy=false;
async function pollDual(){
  if(dualBusy) return; dualBusy=true;
  try{ const d=await J('/api/dual'); $('dbodyA').innerHTML=dualCard(d.a); $('dbodyB').innerHTML=dualCard(d.b); }
  catch(e){} finally{ dualBusy=false; }
}   // thiết bị vừa dò được
function useFound(i){
  FD=SCANF[i]; if(!FD) return;
  $('fid').textContent=FD.id; $('fbaud').textContent=FD.baud; $('ffr').textContent=FR[FD.fr]; $('fexc').textContent=FD.exc?'báo lỗi (exception)':'bình thường';
  const cand=FD.brands||[];
  $('fcand').innerHTML=cand.length?'<table><tr><th></th><th>Hãng / đời máy tool đọc được</th><th>Cài trên biến tần</th></tr>'+
    cand.map(b=>'<tr onclick="fPick('+b+')" style="cursor:pointer"><td><input type="radio" name="fb" value="'+b+'"></td><td><b>'+C.brands[b].name+'</b></td><td style="font-size:12px;color:#4b5563">'+C.brands[b].note+'</td></tr>').join('')+'</table>'
    :'<div class="note" style="color:#b91c1c">Tool chưa nhận ra hãng nào – nhập tay bên dưới.</div>';
  opts($('fall'),C.brands.map(b=>b.name),C.inv.brand); $('fmodel').value='';
  fPick(cand.length?cand[0]:-1); $('fro').checked=true;
  go('found');
}
let FB=-1;   // hãng chọn trong bảng; -1 = nhập tay
function fPick(b){ FB=+b; document.querySelectorAll('input[name=fb]').forEach(r=>r.checked=(+r.value==FB)); $('fmanbox').style.display=FB<0?'block':'none'; fShowNote(); }
function fBrand(){ return FB>=0?FB:+$('fall').value; }
function fShowNote(){ $('fnote').textContent='Cài trên thiết bị: '+C.brands[fBrand()].note; }
async function fSave(toList){
  const b=fBrand(), model=($('fmodel').value||'').trim();
  if(FB<0&&!model&&!confirm('Chưa nhập model. Vẫn lưu theo hồ sơ "'+C.brands[b].name+'"?')) return;
  await fetch('/api/savecfg?t=inv&b='+b+'&id='+FD.id+'&baud='+FD.baud+'&fr='+FD.fr+'&ro='+($('fro').checked?1:0));
  hist=[]; await loadCfg();
  if(toList||model){
    const name=prompt('Tên thiết bị để lưu vào danh sách (không dấu, tối đa 15 ký tự):',model||(C.brands[b].name.slice(0,12)+' '+FD.id));
    if(name){ const d=await J('/api/dev/save?t=inv&name='+encodeURIComponent(name.slice(0,15))); alert(d.ok?'Đã lưu vào danh sách':'Danh sách đầy (tối đa 8)'); await loadCfg(); }
  }
  go('inv');
}
async function rawTest(){
  $('rawres').innerHTML='<div class="note">Đang thử...</div>';
  const d=await J('/api/rawtest');
  if(!d.ok){ $('rawres').innerHTML='<div class="note">'+d.msg+'</div>'; return; }
  const R=['<b style="color:#15803d">Trả lời OK</b>','<b style="color:#b45309">Trả lời báo lỗi</b>','<b style="color:#b91c1c">Không trả lời / sai CRC</b>'];
  $('rawres').innerHTML=d.t.map(t=>'<div class="note" style="font-family:monospace;word-break:break-all">'+t.name+': '+R[t.r]+(t.r==1?' (mã '+t.e+')':'')+'<br>Gửi: '+t.tx+'<br>Nhận: '+t.rx+'</div>').join('');
}

// ---------- điều hướng ----------
// ---------- Danfoss FC protocol ----------
let fcStopFlag=false, fcFound=null;
// [số thông số, hệ số (conversion index, theo bảng manual MG.28.A5.02) hoặc 'h' = hex, tên, s = số có dấu 16 bit]
const FC_PARS=[[640,-2,'Phiên bản phần mềm'],[500,0,'Địa chỉ (500)'],[501,0,'Baud (501, số thứ tự)'],[512,0,'Telegram profile (512)'],
  [518,-1,'Tần số ra (Hz)',1],[520,-2,'Dòng motor (A)'],[524,-1,'Áp motor (V)'],[525,0,'Áp DC (V)'],[522,1,'Công suất (×10 W theo index 1)'],
  [526,0,'Tải nhiệt motor (%)'],[527,0,'Tải nhiệt biến tần (%)'],[537,0,'Nhiệt độ biến tần (°C)'],
  [534,'h','Status word'],[538,'h','Alarm word'],[540,'h','Warning word'],
  [600,0,'Giờ có điện (index 73 – số thô, đối chiếu màn hình)'],[601,0,'Giờ chạy (index 73 – số thô, đối chiếu màn hình)'],
  [602,2,'Bộ đếm kWh (index 2)'],[603,0,'Số lần đóng điện'],[615,0,'Lỗi gần nhất (615 index 1)',0,1]];
const FC_ALM={0x2:'Triplock (khóa lỗi – phải cắt điện để reset)',0x4:'AMT lỗi',0x40:'HPFB bus timeout',0x80:'Standard bus timeout',0x100:'Ngắn mạch',0x200:'Lỗi nguồn switch mode',0x400:'Chạm đất',0x800:'Quá dòng',0x2000:'Thermistor motor',0x4000:'Quá tải motor',0x8000:'Quá tải biến tần',0x10000:'Thấp áp',0x20000:'Quá áp',0x40000:'Mất pha',0x80000:'Live zero',0x100000:'Quá nhiệt tản nhiệt',0x2000000:'Lỗi Profibus',0x8000000:'Lỗi inrush',0x10000000:'Lỗi nội bộ'};
const FC_STW=['Control ready','Biến tần ready','Enabled (không coast)','TRIP (đang lỗi)',null,null,null,'Cảnh báo','Tốc độ = đặt','Điều khiển qua bus','Tần số trong giới hạn','Đang chạy','Quá nhiệt','Quá áp','Quá mô-men','Quá thời gian'];
function fcBits(v,tbl){ const o=[]; if(Array.isArray(tbl)){ for(let b=0;b<16;b++) if((v>>b)&1 && tbl[b]) o.push('bit'+b+' '+tbl[b]); } else { for(const k in tbl) if(v & +k) o.push(tbl[k]); } return o.length?'<br><span style="color:#555">'+o.join(' · ')+'</span>':''; }
const FC_ERR={0:'không có thông số này',1:'không cho phép',2:'quá giới hạn',3:'sai index',4:'không phải mảng',5:'sai kiểu dữ liệu',17:"không đổi được lúc này",130:"không cho đọc qua bus",131:"đang ở setup gốc"};
function fcQ(id,f,p,i){ return '/api/fc?a='+id+'&f='+f+'&b='+$('fcb').value+'&p='+p+'&i='+(i||0); }
function fcRaw(d){ $('fcraw').innerHTML='TX: '+d.tx+'<br>RX: '+d.rx; }
async function fcScan(){
  fcStopFlag=false; fcFound=null; $('fccard').style.display='none';
  const a=+$('fcfrom').value||1, b=+$('fcto').value||31, mode=$('fcf').value;
  const fs = mode=='2' ? [1,0] : [+mode];
  for(let id=a; id<=b && !fcStopFlag; id++){
    for(const f of fs){
      if(f==0 && id>31) continue;
      $('fcprog').textContent='Đang thử ID '+id+' · '+(f?'kiểu Danfoss':'kiểu USS')+' · '+$('fcb').value+' 8E1';
      const d=await J(fcQ(id,f,640,0)); if(!d||!d.ok) continue; fcRaw(d);
      if(d.r==0 || d.r==1){
        fcFound={id:id,f:f};
        $('fcprog').innerHTML='<span class="ok">TÌM THẤY ID '+id+' ('+(f?'kiểu Danfoss':'kiểu USS')+', '+$('fcb').value+' 8E1)</span>';
        $('fcwho').textContent='ID '+id+' · '+$('fcb').value+' 8E1';
        $('fccard').style.display='block'; fcReadAll(); return;
      }
    }
  }
  if(!fcFound) $('fcprog').innerHTML='<span class="bad">'+(fcStopFlag?'Đã dừng':'Không tìm thấy')+'. Thử baud khác, đảo dây 68/69, kiểm tra 500/501 trên bàn phím.</span>';
}
function fcFmt(v,c){ if(c==='h') return v+' (hex '+(v>>>0).toString(16).toUpperCase().padStart(4,'0')+')'; return (v*Math.pow(10,c)).toFixed(c<0?-c:0)+'  <span style="color:#889">(thô '+v+')</span>'; }
async function fcReadAll(){
  if(!fcFound) return; let h='<table><tr><th>Thông số</th><th>Giá trị</th></tr>';
  $('fcres').innerHTML='Đang đọc...';
  for(const [p,c,name,sg,ix] of FC_PARS){
    const d=await J(fcQ(fcFound.id,fcFound.f,p,ix||0)); let t;
    if(d&&d.ok&&d.r==0&&sg&&d.v>=32768&&d.v<65536) d.v-=65536;
    if(!d||!d.ok) t='lỗi'; else if(d.r==0){ t=fcFmt(d.v,c); if(p==534) t+=fcBits(d.v,FC_STW); if(p==538) t+=fcBits(d.v,FC_ALM); } else if(d.r==1) t='<span class="bad">báo lỗi: '+(FC_ERR[d.v]||('mã '+d.v))+'</span>'; else t='<span class="bad">không trả lời</span>';
    h+='<tr><td>'+p+' '+name+'</td><td>'+t+'</td></tr>';
    if(d&&d.ok) fcRaw(d);
  }
  $('fcres').innerHTML=h+'</table><div class="note">Đối chiếu từng số với màn hình biến tần (vào thông số bằng [QUICK MENU] + [+]). Số "thô" là giá trị biến tần gửi, đã nhân theo hệ số (conversion index) trong bảng thông số manual.</div>';
}
async function fcOne(){
  if(!fcFound) return; const p=+$('fcp').value, i=+$('fci').value||0;
  const d=await J(fcQ(fcFound.id,fcFound.f,p,i)); if(!d||!d.ok){ $('fcone').textContent='lỗi'; return; } fcRaw(d);
  $('fcone').innerHTML = d.r==0 ? 'Thông số '+p+(i?'['+i+']':'')+' = <b>'+d.v+'</b> (số thô, tự nhân hệ số theo manual) · status word '+d.stw.toString(16).toUpperCase().padStart(4,'0')+'h'
                      : d.r==1 ? '<span class="bad">Biến tần báo: '+(FC_ERR[d.v]||('mã '+d.v))+'</span>' : '<span class="bad">Không trả lời</span>';
}
// ---------- Jog: giữ nút để chạy, thả ra là dừng ----------
function jogPar(){ const k=C.brands[C.inv.brand].pk; return k==1?16:k==7?78:k==9?0x260:k==10?431:213; }
function jogSc(){ return [9,10].includes(C.brands[C.inv.brand].pk)?100:10; }   // Toshiba F260: 0.01 Hz, còn lại 0.1 Hz   // PowerFlex: A078   // Delta VFD-M: Pr.16 · Danfoss VLT 2800: 213 (cả hai đơn vị 0.1 Hz)
async function jogLoad(){ const P=jogPar(); $('jogpar').textContent=P==16?'Pr.16 Delta':P==78?'A078 PowerFlex':P==0x260?'F260 Toshiba':P==431?'A431 PowerFlex 525':'thông số 213';
  const d=await J('/api/rd?t=inv&a='+P+'&n=1'); if(d&&d.ok&&d.v) $('jogcur').textContent=(d.v[0]/jogSc()).toFixed(jogSc()==100?2:1)+' Hz (thô '+d.v[0]+')'+(d.v[0]/jogSc()>60?' – quá cao, nút Jog bị khoá':''); }
async function jogSet(){
  const hz=parseFloat($('joghz').value); if(isNaN(hz)||hz<0||hz>60){ alert('Nhập 0 – 60 Hz'); return; }
  const d=await J('/api/wr?t=inv&a='+jogPar()+'&v='+Math.round(hz*jogSc())); $('jogcur').textContent=d&&d.ok?'đang đọc lại...':'LỖI: '+((d&&d.rc)||'không ghi được');
  if(d&&d.ok) jogLoad();
}
let jogT=null;
function jogDown(c,e){ if(e) e.preventDefault(); if(jogT) return; fetch('/api/cmd?c='+c); jogT=setInterval(()=>fetch('/api/cmd?c='+c),400); }
function jogUp(){ if(!jogT) return; clearInterval(jogT); jogT=null; J('/api/cmd?c=stop').then(pollInv); }
// ---------- Nghe đường 485 ----------
// đoán hãng theo địa chỉ hay gặp (chỉ là gợi ý - đối chiếu thực tế)
function snGuess(x){
  if(x.p==2) return ' · <i>Danfoss (FC protocol)</i>';
  if(x.p==3) return ' · <i>đồng hồ nhiệt RKC</i>';
  const a=x.a, g=[[0x2100,0x2106,'Delta VFD-M hoặc PowerFlex 4/40 (2100H…)'],[0x2000,0x2002,'Delta hoặc PowerFlex (lệnh 2000H…)'],[0x0020,0x0031,'Yaskawa (0020H…)'],[0x0001,0x0002,'Yaskawa (lệnh 0001H…)'],[0xFA00,0xFA01,'Toshiba (lệnh FA00H)'],[0xFC90,0xFD07,'Toshiba (FD00H…)'],
    [0x0800,0x08FF,'Fuji (nhóm M)'],[0x0F00,0x0FFF,'Fuji (nhóm W)'],[16009,16999,'Danfoss FC 301/302 (16-xx)'],[49999,50010,'Danfoss FC (CTW/REF)'],[2999,3300,'Schneider PM (3000…)'],[0x2000,0x2001,'PowerFlex (2000H…)'],[0x0000,0x0019,'đồng hồ nhiệt RKC Modbus (00H PV, 06H SV)']];
  for(const [lo,hi,n] of g) if(a>=lo&&a<=hi) return ' · <i>có thể: '+n+'</i>';
  return '';
}
let snTimer=null, snAutoOn=false;
const FCNAME={1:'đọc coil',2:'đọc ngõ vào',3:'đọc holding',4:'đọc input reg',5:'ghi coil',6:'ghi 1 thanh ghi',15:'ghi nhiều coil',16:'ghi nhiều thanh ghi'};
function hx4(v){ return (v>>>0).toString(16).toUpperCase().padStart(4,'0'); }
function ctwTxt(c){
  if(!((c>>10)&1)) return 'bit10 = 0: bỏ qua (chỉ đọc/ghi thông số)';
  const o=[]; o.push((c>>6)&1?'<b>CHẠY</b>':'<b>DỪNG</b> (ramp)'); if(!((c>>3)&1)) o.push('COAST (thả trôi)'); if(!((c>>4)&1)) o.push('dừng nhanh');
  if(!((c>>2)&1)) o.push('hãm DC'); if((c>>7)&1) o.push('reset'); if((c>>8)&1) o.push('jog'); if((c>>15)&1) o.push('<b>đảo chiều</b>'); if((c>>9)&1) o.push('ramp 2');
  const st=((c>>13)&3)+1; if(st>1) o.push('setup '+st); const pr=c&3; if(pr) o.push('preset '+(pr+1)); return o.join(' · ');
}
function refTxt(r){ const s=r>32767?r-65536:r, pc=s*100/16384, mx=parseFloat($('snmax').value)||0; return pc.toFixed(1)+' %'+(mx?' ≈ '+(pc*mx/100).toFixed(2)+' Hz':''); }
function snItem(x){
  const per=x.dt?(x.dt>=1000?(x.dt/1000).toFixed(1)+' s':x.dt+' ms'):'1 lần', lat=x.lat>=0?' · trả lời sau '+x.lat+' ms':'';
  const miss=x.miss?' · <span class="bad">'+x.miss+' lần KHÔNG trả lời'+(x.n==0?' (thiết bị im lặng)':'')+'</span>':'';
  const head='<b>ID '+x.id+'</b> · '+x.n+' lần · mỗi '+per+lat+miss+(x.age>5000?' · <span class="bad">ngừng '+Math.round(x.age/1000)+' s</span>':'')+snGuess(x);
  if(x.p==3){ const k=String.fromCharCode(x.a>>8)+String.fromCharCode(x.a&255), P=TC_P.find(q=>q[0]==k), dv=x.c==255?0:x.c;
    const val=v=>(v/Math.pow(10,dv)).toFixed(dv);
    return '<div style="border-bottom:1px solid #e5e7eb;padding:4px 0">'+head.replace('<b>ID '+x.id+'</b>','<b>RKC Add '+(x.id==255?'?':x.id)+'</b>')+'<br>'+(x.fc==0x71?'<b class="bad">HMI GHI</b> ':'Đọc ')+'<b>'+k+'</b> '+(P?P[1]:'')+
      ': <b>'+(x.v.length?val(x.v[0]):'--')+'</b>'+(x.n>1&&x.v.length?' · min '+val(x.mn)+' / max '+val(x.mx)+' · đổi '+x.chg+' lần':'')+'</div>'; }
  if(x.p==1){
    const a=hx4(x.a)+'H', w=x.fc==5||x.fc==6||x.fc==15||x.fc==16;
    let v=x.v.map(k=>k+' ('+hx4(k)+'h)').join(', ');
    return '<div style="border-bottom:1px solid #e5e7eb;padding:4px 0">'+head+'<br>Modbus FC'+String(x.fc).padStart(2,'0')+' '+(FCNAME[x.fc]||'')+': <b>'+a+'</b> (= '+x.a+')'+(x.c>1?' × '+x.c:'')+
      (w?' – <b>MASTER GHI</b>':'')+'<br>Giá trị: '+(v||'--')+(x.n>1&&x.v.length?' · min '+x.mn+' / max '+x.mx+' · đổi '+x.chg+' lần':'')+'</div>';
  }
  let body='';
  if(x.fc==0x50) body='Lệnh master: CTW <b>'+hx4(x.v[0])+'h</b> → '+ctwTxt(x.v[0])+'<br>REF '+hx4(x.v[1])+'h → <b>'+refTxt(x.v[1])+'</b> · đổi '+x.chg+' lần';
  else if(x.fc==0x51) body='Biến tần trả lời: STW <b>'+hx4(x.v[0])+'h</b>'+fcBits(x.v[0],FC_STW)+'<br>MAV (tần số ra) '+hx4(x.v[1])+'h → <b>'+refTxt(x.v[1])+'</b>';
  else if(x.fc==0x60) body='Master <b>đọc thông số '+x.a+(x.c?'['+x.c+']':'')+'</b> = '+(x.v.length?x.v[0]:'--')+(x.n>1?' · min '+x.mn+' / max '+x.mx:'');
  else if(x.fc==0x61) body='Master <b>GHI thông số '+x.a+(x.c?'['+x.c+']':'')+'</b> = '+(x.v.length?x.v[0]:'--');
  return '<div style="border-bottom:1px solid #e5e7eb;padding:4px 0">'+head+' · Danfoss FC<br>'+body+'</div>';
}
async function snPoll(){
  try{ const d=await J('/api/sniff/status');
    const fr=['8N1','8N2','8E1','8O1'][d.f]||'?';
    $('snst').innerHTML=(d.on?'<span class="ok">● đang nghe</span>':'Đã dừng')+' · '+d.b+' '+fr+' · '+d.s+' s · '+d.bytes+' byte · <b>'+d.ok+'</b> khung hợp lệ · '+d.bad+' byte lỗi/không nhận ra'+
      (d.on&&d.bytes==0&&d.s>3?'<br><span class="bad">Không nhận được byte nào: kiểm tra dây A/B, đường dây có đang chạy không.</span>':'')+
      (d.on&&d.bytes>50&&d.ok==0?'<br><span class="bad">Có byte nhưng không ra khung: sai baud / khung, hoặc giao thức khác. Bấm "Tự dò".</span>':'');
    const it=d.items.slice().sort((a,b)=>a.id-b.id||a.p-b.p||a.fc-b.fc||a.a-b.a);
    const ids=[...new Set(it.map(x=>(x.p==2?'FC ':'')+x.id))];
    $('snsum').innerHTML=it.length?'<div class="note">Thấy <b>'+ids.length+'</b> thiết bị được hỏi: ID '+ids.join(', ')+'. Thiết bị không bao giờ được master hỏi sẽ không hiện ở đây.</div>'+it.map(snItem).join(''):'Chưa có khung nào.';
    $('snlog').textContent=d.log.join('\n')||'--';
  }catch(e){}
}
async function snStart(){ await J('/api/sniff/start?b='+$('snb').value+'&f='+$('snf').value+'&p='+$('snp').value); if(snTimer) clearInterval(snTimer); snTimer=setInterval(snPoll,1000); snPoll(); }
async function snStop(){ snAutoOn=false; if(snTimer){clearInterval(snTimer); snTimer=null;} await fetch('/api/sniff/stop'); snPoll(); }
async function snAuto(){
  snAutoOn=true; if(snTimer){clearInterval(snTimer); snTimer=null;}
  const B=[9600,19200,4800,38400,2400,57600,115200], best={ok:0};
  for(const b of B){ for(const f of [0,2,1,3]){
    if(!snAutoOn) return;
    $('snst').textContent='Đang thử '+b+' '+['8N1','8N2','8E1','8O1'][f]+' ...';
    await J('/api/sniff/start?b='+b+'&f='+f+'&p='+$('snp').value); await new Promise(r=>setTimeout(r,1500));
    const d=await J('/api/sniff/status'); if(d.ok>best.ok){ best.ok=d.ok; best.b=b; best.f=f; }
  } if(best.ok>=3) break; }
  if(!best.ok){ $('snst').innerHTML='<span class="bad">Không tìm thấy khung hợp lệ ở mọi baud. Kiểm tra dây A/B (thử đảo), đường dây có đang chạy không.</span>'; await fetch('/api/sniff/stop'); return; }
  $('snb').value=best.b; $('snf').value=best.f; snStart();
  setTimeout(()=>{ $('snst').innerHTML+='<br>Tự dò: <b>'+best.b+' '+['8N1','8N2','8E1','8O1'][best.f]+'</b>. Lưu ý: chỉ nghe thì 8N1 và 8E1/8O1 có thể cùng đọc ra đúng – đối chiếu cài đặt trên thiết bị.'; },1200);
}
// ---------- WiFi Internet + cập nhật từ Internet ----------
let netTimer=null;
async function netScan(){
  $('nscan').textContent='Đang dò… (3–5 giây, điện thoại có thể rớt WiFi Modbus-Tool 1–2 giây)';
  const d=await J('/api/net/scan'); if(!d||!d.ok){ $('nscan').innerHTML='<span class="bad">Không dò được – thử lại</span>'; return; }
  if(!d.l.length){ $('nscan').textContent='Không thấy WiFi nào'; return; }
  $('nscan').innerHTML='Bấm vào tên để chọn:'+d.l.map(w=>'<div class="dev" style="cursor:pointer" onclick="$(\'nssid\').value=this.dataset.s;$(\'npass\').focus()" data-s="'+w.s.replace(/"/g,'&quot;')+'"><b>'+w.s.replace(/</g,'&lt;')+'</b><span>'+(w.r>-60?'mạnh':w.r>-75?'vừa':'yếu')+' ('+w.r+' dBm)'+(w.o?' · không mật khẩu':'')+'</span></div>').join('');
}
async function netLoad(){
  const d=await J('/api/net'); if(!d) return;
  $('nver').textContent=d.ver; if(!$('nssid').value) $('nssid').value=d.ssid; if(!$('nurl').value) $('nurl').value=d.url;
  $('nst').innerHTML=d.ssid?(d.st?'<span class="ok">đã vào "'+d.ssid+'" · '+d.ip+' · '+d.rssi+' dBm</span>':'<span class="bad">chưa vào được "'+d.ssid+'" (sai mật khẩu / ngoài vùng sóng?)</span>'):'chưa cài';
  if(d.upd==2||d.upd==1){ $('nbar').style.width=Math.max(0,d.pct)+'%'; $('nmsg').textContent='Đang tải bản mới '+Math.max(0,d.pct)+'% … không tắt nguồn'; }
  else if(d.upd==3){ $('nmsg').innerHTML=(d.msg.indexOf('xong')>=0?'<span class="ok">':'<span class="bad">')+d.msg+'</span>'; if(netTimer&&d.msg.indexOf('xong')<0){clearInterval(netTimer);netTimer=null;} }
}
async function netSave(){
  await J('/api/net/save?ssid='+encodeURIComponent($('nssid').value)+'&pass='+encodeURIComponent($('npass').value)+'&url='+encodeURIComponent($('nurl').value));
  $('npass').value=''; $('nmsg').textContent='Đã lưu, đang vào WiFi… (điện thoại có thể rớt WiFi Modbus-Tool vài giây, vào lại nếu cần)';
  setTimeout(netLoad,6000); setTimeout(netLoad,12000);
}
async function netCheck(){
  $('nmsg').textContent='Đang kiểm tra…'; const d=await J('/api/net/check');
  if(!d||!d.ok){ $('nmsg').innerHTML='<span class="bad">'+((d&&d.msg)||'lỗi')+'</span>'; $('nupd').style.display='none'; return; }
  $('nmsg').innerHTML='Bản trên Internet: <b>'+d.remote+'</b> · đang chạy: <b>'+d.cur+'</b> → '+(d.newer?'<span class="ok">CÓ BẢN MỚI</span>':'đã là bản mới nhất');
  $('nupd').style.display=d.newer?'':'none';
}
async function netUpd(){
  if(!confirm('Tải và cài bản mới từ Internet?\nBiến tần đã DỪNG chưa? Không tắt nguồn tool trong lúc cập nhật.')) return;
  const d=await J('/api/net/update'); if(!d||!d.ok){ $('nmsg').innerHTML='<span class="bad">'+((d&&d.msg)||'lỗi')+'</span>'; return; }
  $('nupd').style.display='none'; if(netTimer) clearInterval(netTimer); netTimer=setInterval(netLoad,1000);
  setTimeout(()=>{ $('nmsg').innerHTML+='<br>Nếu trang không phản hồi: chờ 1–2 phút, vào lại WiFi Modbus-Tool, tải lại trang, xem phiên bản.'; },20000);
}
// ---------- Cập nhật OTA ----------
const BOARD='esp32';
function otaGo(){
  const fl=$('otaf').files[0]; if(!fl){ alert('Chọn file .bin'); return; }
  const n=fl.name.toLowerCase();
  if(!n.endsWith('.bin')||/bootloader|partitions|merged|boot_app/.test(n)){ alert('Sai file: cần file firmware *.ino.*.bin (không phải bootloader / partitions / merged)'); return; }
  if(BOARD=='esp32' && !/esp32/.test(n)){ if(!confirm('Tên file không có chữ esp32 – có thể là file của ESP8266. Vẫn cập nhật?')) return; }
  if(BOARD=='esp8266' && /esp32/.test(n)){ alert('File này của ESP32, board đang là ESP8266'); return; }
  if(!confirm('Cập nhật "'+fl.name+'" ('+Math.round(fl.size/1024)+' KB)?\nBiến tần đã DỪNG chưa?')) return;
  const fd=new FormData(); fd.append('f',fl,fl.name); const x=new XMLHttpRequest();
  x.upload.onprogress=e=>{ if(e.lengthComputable){ const p=Math.round(e.loaded*100/e.total); $('otabar').style.width=p+'%'; $('otast').textContent='Đang gửi '+p+'% …'; } };
  x.onload=()=>{ let d={}; try{ d=JSON.parse(x.responseText); }catch(e){}
    $('otast').innerHTML=d.ok?'<span class="ok">'+d.msg+' Chờ ~10 giây, vào lại WiFi Modbus-Tool rồi tải lại trang. Xem nhãn phiên bản ở trang chủ để chắc đã lên bản mới.</span>':'<span class="bad">LỖI: '+(d.msg||x.status)+'</span>'; };
  x.onerror=()=>{ $('otast').innerHTML='<span class="bad">Mất kết nối khi gửi – thử lại (board vẫn chạy bản cũ)</span>'; };
  x.open('POST','/api/ota'); x.send(fd); $('otast').textContent='Đang gửi…';
}
// ---------- ĐỒNG HỒ NHIỆT RKC ----------
const TC_P=[['M1','Nhiệt độ đo PV',1],['M2','Dòng CT1 (A)',1],['M3','Dòng CT2 (A)',1],['AA','Cảnh báo 1 (1 = đang báo)',1],['AB','Cảnh báo 2 (1 = đang báo)',1],
 ['B1','Đứt cảm biến (1 = đứt)',1],['ER','Mã lỗi (0 = bình thường)',1],['S1','Nhiệt độ đặt SV',0],['A1','Cài cảnh báo 1',0],['A2','Cài cảnh báo 2',0],
 ['A3','Cảnh báo đứt điện trở 1 (A)',0],['A4','Cảnh báo đứt điện trở 2 (A)',0],['A5','Cảnh báo vòng điều khiển LBA',0],['A6','Vùng chết LBA',0],
 ['G1','Tự dò PID – AT (1 = chạy)',0],['G2','Self-tuning ST (1 = chạy)',0],['P1','Dải tỉ lệ P (nóng)',0],['I1','Tích phân I (giây)',0],['D1','Vi phân D (giây)',0],
 ['W1','Chống bão hoà ARW (%)',0],['T0','Chu kỳ ngõ ra nóng (giây)',0],['P2','Dải P lạnh (% P nóng)',0],['V1','Vùng chết nóng/lạnh',0],['T1','Chu kỳ ngõ ra lạnh (giây)',0],
 ['PB','Bù sai số PV (PV bias)',0],['LK','Khoá phím (0 = không khoá)',0],['SR','RUN/STOP (0 = RUN, 1 = STOP)',0],['EB','Lưu EEPROM (0 = lưu, 1 = không lưu)',0],['EM','EEPROM khớp RAM (1 = khớp)',1]];
let tcCfgLoaded=false, tcLast=null, tcParDev=-1, tcParVals={};
function tcPname(p){ return p==1?'RKC':p==2?'Modbus':'?'; }
async function tcPoll(){
  const d=await J('/api/tc'); if(!d) return; tcLast=d;
  if(!tcCfgLoaded){ tcCfgLoaded=true; $('tcp').value=d.cfg.p; $('tcb').value=d.cfg.b; $('tcf').value=d.cfg.f; $('tcd').value=d.cfg.d; $('tcids').value=d.cfg.ids; $('tcnm').value=d.cfg.nm; }
  $('tcmsg').textContent=d.msg; $('tcraw').textContent=d.raw?('Khung cuối: '+d.raw):'';
  const s=d.scan; $('tcscan').innerHTML=(s.on?'Đang dò địa chỉ '+s.cur+' / '+s.to+' … <a href="#" onclick="tcScanStop();return false">Dừng</a><br>':'')+
    (s.found.length?'Tìm thấy: '+s.found.map(x=>'<b>Add '+x.id+'</b> ('+tcPname(x.p)+', PV '+x.pv+') <a href="#" onclick="tcUse('+x.id+','+x.p+');return false">dùng</a>').join(' · '):(s.on?'':''));
  let h='';
  d.d.forEach((x,i)=>{
    const lamp=(v,t)=>v<0?'':'<span class="pill" style="background:'+(v?'#fecaca':'#dcfce7')+'">'+t+(v?' BÁO':' tắt')+'</span>';
    h+='<div class="card"><h2>'+x.name+' <span class="pill">Add '+x.id+' · '+tcPname(x.p)+'</span> '+(x.ok?'<span class="ok">● đọc được</span>':'<span class="bad">● không trả lời</span>')+'</h2>'+
      '<div class="grid"><div class="kv"><span>PV – đang đo</span><b style="font-size:34px;color:#16a34a">'+f(x.pv,x.dd)+'</b></div>'+
      '<div class="kv"><span>SV – nhiệt độ đặt</span><b style="font-size:34px;color:#dc2626">'+f(x.sv,x.dd)+'</b></div></div>'+
      '<div style="margin:8px 0">'+lamp(x.al1,'AL1')+lamp(x.al2,'AL2')+(x.bo==1?'<span class="pill" style="background:#fecaca">ĐỨT CẢM BIẾN</span>':'')+
      (x.sr==1?'<span class="pill" style="background:#fde68a">STOP – không gia nhiệt</span>':x.sr==0?'<span class="pill">RUN</span>':'')+(x.at==1?'<span class="pill" style="background:#ddd6fe">ĐANG AT</span>':'')+
      (x.er>0?'<span class="pill" style="background:#fecaca">Lỗi '+x.er+'</span>':'')+
      (isNaN(x.a1)||x.a1==null?'':' <small>AL1 cài '+f(x.a1,x.dd)+'</small>')+(isNaN(x.a2)||x.a2==null?'':' <small>· AL2 cài '+f(x.a2,x.dd)+'</small>')+'</div>'+
      '<div class="g3"><button class="wr" onclick="tcSetSv('+i+')">Đặt SV</button>'+
      '<button class="'+(x.sr==1?'fwd':'stop')+'" onclick="tcRunStop('+i+')">'+(x.sr==1?'RUN':'STOP')+'</button>'+
      '<button style="background:#0f766e" onclick="tcPars('+i+')">Thông số</button></div></div>';
  });
  $('tclist').innerHTML=h||'<div class="card note">Chưa có địa chỉ – nhập ở trên hoặc bấm Dò.</div>';
}
async function tcSaveCfg(){
  await J('/api/tc/save?p='+$('tcp').value+'&b='+$('tcb').value+'&f='+$('tcf').value+'&d='+$('tcd').value+'&ids='+encodeURIComponent($('tcids').value)+'&nm='+encodeURIComponent($('tcnm').value));
  tcPoll();
}
async function tcScan(){ await tcSaveCfg(); await J('/api/tc/scan?a=0&z=99'); tcPoll(); }
async function tcScanStop(){ await J('/api/tc/scan?stop=1'); tcPoll(); }
function tcUse(id,p){ const l=$('tcids').value.split(',').map(s=>s.trim()).filter(s=>s!=''); if(!l.includes(String(id))) l.push(String(id));
  if(l.length>1 && l[0]=='0' && id!=0) l.shift(); $('tcids').value=l.join(','); if(p) $('tcp').value=p; tcSaveCfg(); }
async function tcWr(i,k,v){ const d=await J('/api/tc/wr?i='+i+'&k='+k+'&v='+encodeURIComponent(v)); alert(d?d.msg:'Lỗi kết nối'); tcPoll(); return d&&d.ok; }
function tcSetSv(i){ const x=tcLast.d[i]; const v=prompt('Nhiệt độ đặt SV mới cho '+x.name+' (đang '+f(x.sv,x.dd)+')'); if(v==null||v.trim()=='') return;
  if(isNaN(parseFloat(v))) { alert('Nhập số'); return; } if(!confirm('Đặt SV = '+v+' cho '+x.name+'?')) return; tcWr(i,'S1',v); }
function tcRunStop(i){ const x=tcLast.d[i], v=x.sr==1?0:1; if(!confirm((v?'STOP – NGỪNG gia nhiệt ':'RUN – cho chạy ')+x.name+'?')) return; tcWr(i,'SR',v); }
async function tcPars(i){
  tcParDev=i; const x=tcLast.d[i]; $('tcparcard').style.display='block'; $('tcpartitle').textContent='Thông số – '+x.name+' (Add '+x.id+')';
  $('tcpar').innerHTML='<tr><td>Đang đọc… (khoảng 5–10 giây)</td></tr>'; $('tcparcard').scrollIntoView();
  const d=await J('/api/tc/rd?i='+i); if(!d||!d.ok){ $('tcpar').innerHTML='<tr><td class="bad">Không đọc được</td></tr>'; return; }
  tcParVals=d.v; let h='<tr><th>Mã</th><th>Tên</th><th>Giá trị</th><th></th></tr>';
  TC_P.forEach(p=>{ const v=d.v[p[0]]; if(v===undefined) return;
    h+='<tr><td>'+p[0]+'</td><td>'+p[1]+'</td><td><b>'+(v==null?'<span style="color:#aaa">không có</span>':v)+'</b></td><td>'+
      (!p[2]&&v!=null?'<button style="width:auto;padding:4px 10px;font-size:13px" class="wr" onclick="tcEdit(\''+p[0]+'\')">Sửa</button>':'')+'</td></tr>'; });
  $('tcpar').innerHTML=h;
}
async function tcEdit(k){ const p=TC_P.find(q=>q[0]==k); let msg=p[1]+' ('+k+') đang = '+tcParVals[k]+'\nGiá trị mới:';
  if(k=='G1') msg+='\n(1 = BẮT ĐẦU tự dò PID: nhiệt độ sẽ dao động lên xuống vài lần, chỉ làm khi lò được phép)';
  const v=prompt(msg); if(v==null||v.trim()==''||isNaN(parseFloat(v))) return;
  if(!confirm('Ghi '+k+' = '+v+'?')) return; if(await tcWr(tcParDev,k,v)) tcPars(tcParDev); }
function tcCsv(){ const x=tcLast.d[tcParDev]; let c='code,ten,gia tri\n'; TC_P.forEach(p=>{ const v=tcParVals[p[0]]; if(v!==undefined) c+=p[0]+','+p[1].replace(/,/g,' ')+','+(v==null?'':v)+'\n'; });
  const a=document.createElement('a'); a.href=URL.createObjectURL(new Blob(['﻿'+c],{type:'text/csv'})); a.download='RKC_'+x.name.replace(/[^\w]/g,'_')+'_Add'+x.id+'.csv'; a.click(); }
async function go(v){
  view=v; document.querySelectorAll('.v').forEach(e=>e.style.display='none'); $(v).style.display='block';
  if(timer){clearInterval(timer);timer=null;}
  if(v!='scan') await fetch('/api/scan/stop');
  if(v!='fc') fcStopFlag=true;
  if(v=='dual') dualOpts();
  await fetch('/api/mode?m='+(v=='inv'?'i':v=='pm'?'p':v=='tc'?'t':v=='dual'?dualQ():'n'));
  if(v=='dual'){ pollDual(); timer=setInterval(pollDual,1000); }
  if(v=='inv'){ pollInv(); timer=setInterval(pollInv,1000); bkList(); }
  if(v=='pm'){ pollPm(); timer=setInterval(pollPm,2000); }
  if(v=='tc'){ tcCfgLoaded=false; tcPoll(); timer=setInterval(tcPoll,1500); }
  if(v=='scan'){ scanPoll(); }
  if(v=='diag'){ diagRun(); }
}
$('rawinv').innerHTML=rawBox('inv',false); $('rawpm').innerHTML=rawBox('pm',true);
loadCfg().then(()=>go('home'));
J('/api/net').then(d=>{ if(d&&d.ver) document.querySelector('h1 .pill').textContent=(BOARD=='esp32'?'ESP32 · ':'bản ')+d.ver; });
</script></body></html>)HTML";

// =====================================================================
//  API
// =====================================================================
void sendJson(const String& j) { server.send(200, "application/json", j); }
void sendBusy() { sendJson("{\"ok\":false,\"busy\":1,\"msg\":\"Dang doc bien tan, thu lai\"}"); }
String connJson(const Conn& c) {
  return "{\"brand\":" + String(c.brand) + ",\"id\":" + String(c.id) + ",\"baud\":" + String(c.baud) +
         ",\"fr\":" + String(c.fr) + ",\"ro\":" + String(c.ro) + "}";
}

void handleCfg() {
  String j = "{\"brands\":[";
  for (uint8_t i = 0; i < BRAND_COUNT; i++) {
    const Brand& b = BRANDS[i];
    if (i) j += ",";
    j += "{\"name\":" + jstr(b.name) + ",\"note\":" + jstr(b.note) + ",\"hint\":" + jstr(b.parHint) +
         ",\"baud\":" + String(b.defBaud) + ",\"fr\":" + String(b.defFr) + ",\"pk\":" + String(b.parKind) + "}";
  }
  j += "],\"meters\":[";
  for (uint8_t i = 0; i < METER_COUNT; i++) { if (i) j += ",";
    j += "{\"name\":" + jstr(METERS[i].name) + ",\"m1\":" + String(METERS[i].minus1) + ",\"fc04\":" + String(METERS[i].fc04) + "}"; }
  j += "],\"inv\":" + connJson(cfg.inv) + ",\"pm\":" + connJson(cfg.pm) + ",\"devs\":[";
  bool first = true;
  for (uint8_t i = 0; i < DEV_MAX; i++) {
    const Dev& d = cfg.devs[i];
    if (d.type > 1) continue;
    if (!first) j += ",";
    first = false;
    j += "{\"i\":" + String(i) + ",\"name\":" + jstr(d.name) + ",\"type\":" + String(d.type) +
         ",\"brand\":" + String(d.c.brand) + ",\"id\":" + String(d.c.id) + ",\"baud\":" + String(d.c.baud) +
         ",\"fr\":" + String(d.c.fr) + ",\"ro\":" + String(d.c.ro) + "}";
  }
  j += "]}";
  sendJson(j);
}

void handleSaveCfg() { BusLock L(3000);
  Conn c;
  c.id = constrain(server.arg("id").toInt(), 1, 247);
  c.baud = server.arg("baud").toInt(); if (c.baud < 1200 || c.baud > 115200) c.baud = 9600;
  c.fr = constrain(server.arg("fr").toInt(), 0, 3);
  if (server.arg("t") == "inv") {
    c.brand = constrain(server.arg("b").toInt(), 0, BRAND_COUNT - 1);
    c.ro = server.arg("ro") == "1" ? 1 : 0;
    cfg.inv = c; inv = InvStatus();
    danCtw = DAN_STOP; danRef = 0;
  } else {
    c.brand = constrain(server.arg("b").toInt(), 0, METER_COUNT - 1);   // model đồng hồ
    c.ro = (server.arg("m1") == "1" ? 1 : 0) | (server.arg("sw") == "1" ? 2 : 0);   // bit0 trừ 1, bit1 đảo word
    cfg.pm = c; pm = PmStatus();
  }
  saveCfg(); cfgGen++; fcCtl = false; fcRefOk = false; lastPoll = 0; invFails = 0;
  lastMsg = "Da luu ket noi";
  sendJson("{\"ok\":true}");
}

void handleDevSave() { BusLock L(3000);
  String t = server.arg("t"), name = server.arg("name");
  uint8_t type = (t == "pm") ? 1 : 0;
  int slot = -1;
  for (uint8_t i = 0; i < DEV_MAX; i++)          // trùng tên thì ghi đè
    if (cfg.devs[i].type <= 1 && name == cfg.devs[i].name) { slot = i; break; }
  if (slot < 0) for (uint8_t i = 0; i < DEV_MAX; i++) if (cfg.devs[i].type > 1) { slot = i; break; }
  if (slot < 0) { sendJson("{\"ok\":false}"); return; }
  Dev& d = cfg.devs[slot];
  memset(d.name, 0, sizeof(d.name));
  name.toCharArray(d.name, sizeof(d.name));
  d.type = type;
  d.c = type ? cfg.pm : cfg.inv;
  saveCfg();
  sendJson("{\"ok\":true}");
}
void handleDevLoad() { BusLock L(3000);
  uint8_t i = server.arg("i").toInt();
  if (i >= DEV_MAX || cfg.devs[i].type > 1) { sendJson("{\"ok\":false,\"type\":0}"); return; }
  if (cfg.devs[i].type == 0) { cfg.inv = cfg.devs[i].c; inv = InvStatus(); danCtw = DAN_STOP; danRef = 0; }
  else { cfg.pm = cfg.devs[i].c; pm = PmStatus(); }
  saveCfg(); cfgGen++; fcCtl = false; fcRefOk = false; lastPoll = 0; invFails = 0;
  sendJson("{\"ok\":true,\"type\":" + String(cfg.devs[i].type) + "}");
}
void handleDevDel() { BusLock L(3000);
  uint8_t i = server.arg("i").toInt();
  if (i < DEV_MAX) { cfg.devs[i].type = 0xFF; saveCfg(); }
  sendJson("{\"ok\":true}");
}

// ---- 2 BIẾN TẦN TRÊN 1 TRANG: đọc luân phiên 2 thiết bị trong danh sách (chỉ đọc) ----
int8_t dIdx[2] = { -1, -1 };
InvStatus dInv[2];
float dBase[2] = { 50.0, 50.0 };
uint8_t dFails[2] = { 0, 0 }, dSlow[2] = { 0, 0 }, dTurn = 0;
void pollDual() {
  for (uint8_t t = 0; t < 2; t++) {
    uint8_t k = dTurn; dTurn ^= 1;
    if (dIdx[k] < 0 || dIdx[k] >= DEV_MAX || cfg.devs[dIdx[k]].type != 0) continue;
    Conn keep = cfg.inv; InvStatus keepI = inv; float kb = baseHz; uint8_t kf = invFails, ks = slowCnt;
    uint32_t gen = cfgGen;
    cfg.inv = cfg.devs[dIdx[k]].c; inv = dInv[k]; baseHz = dBase[k]; invFails = dFails[k]; slowCnt = dSlow[k];
    pollInv();
    dInv[k] = inv; dBase[k] = baseHz; dFails[k] = invFails; dSlow[k] = slowCnt;
    if (gen == cfgGen) cfg.inv = keep;          // trả lại cài đặt trang Biến tần (trừ khi vừa có người đổi)
    inv = keepI; baseHz = kb; invFails = kf; slowCnt = ks;
    return;
  }
}

extern bool snOn;
void tcStopScan(); void tcLoad(); void tcPoll(); void tcScanStep();
void handleMode() { BusLock L(3000);
  String m = server.arg("m");
  snOn = false;
  devMode = m.length() ? m.charAt(0) : 'n';
  if (devMode != 't') tcStopScan();
  if (devMode == 'd') {
    for (uint8_t k = 0; k < 2; k++) {
      int v = server.arg(k ? "b" : "a").length() ? server.arg(k ? "b" : "a").toInt() : -1;
      if (v != dIdx[k]) { dIdx[k] = v; dInv[k] = InvStatus(); dBase[k] = 50.0; dFails[k] = 0; dSlow[k] = 0; }
    }
    dTurn = 0;
  }
  lastPoll = 0;
  sendJson("{\"ok\":true}");
}

String invCore(const InvStatus& x, float bh) {
  String j = "\"ok\":" + String(x.ok ? "true" : "false") + ",\"rc\":" + jstr(rcText(x.rc).c_str());
  j += ",\"err\":" + String(x.err) + ",\"status\":" + String(x.status);
  if (devMode == 'i' && ((B().parKind == 8 && fcCtl && (fcCtw & 0x0100)) || ((B().parKind == 1 || B().parKind == 7 || B().parKind == 9 || B().parKind == 10) && dlJog))) j += ",\"jog\":1";   // đang gửi lệnh jog
  j += ",\"fcmd\":" + num(x.fCmd, 2) + ",\"fout\":" + num(x.fOut, 2) + ",\"iout\":" + num(x.iOut, 2);
  j += ",\"vout\":" + num(x.vOut, 1) + ",\"vdc\":" + num(x.vDc, 1) + ",\"bhz\":" + num(bh, 1) + ",\"load\":" + num(x.load, 0) + ",\"kwh\":" + num(x.kwh, 3) + ",\"runh\":" + num(x.runH, 0) + ",\"onh\":" + num(x.onH, 0) + ",\"starts\":" + num(x.starts, 0);
  return j;
}
void handleDual() {
  String j = "{";
  for (uint8_t k = 0; k < 2; k++) {
    if (k) j += ",";
    j += k ? "\"b\":" : "\"a\":";
    if (dIdx[k] < 0) { j += "null"; continue; }
    j += "{\"i\":" + String(dIdx[k]) + "," + invCore(dInv[k], dBase[k]) + "}";
  }
  j += "}";
  sendJson(j);
}
void handleInv() {
  String j = "{" + invCore(inv, baseHz) + ",\"msg\":" + jstr(lastMsg.c_str());
  j += ",\"pk\":[" + String(pktOk) + "," + String(pktCrc) + "," + String(pktTmo) + "," + String(pktOther) + "]}";
  sendJson(j);
}
void handlePm() {
  String j = "{\"ok\":" + String(pm.ok ? "true" : "false") + ",\"rc\":" + jstr(rcText(pm.rc).c_str());
  j += ",\"hz\":" + num(pm.hz, 2) + ",\"vln\":" + num(pm.vlnAvg, 1) + ",\"vll\":" + num(pm.vllAvg, 1);
  j += ",\"ia\":" + num(pm.iAvg, 2) + ",\"kw\":" + num(pm.pKw, 3) + ",\"pf\":" + num(pm.pf, 3);
  j += ",\"i1\":" + num(pm.i1, 2) + ",\"i2\":" + num(pm.i2, 2) + ",\"i3\":" + num(pm.i3, 2);
  j += ",\"v1n\":" + num(pm.v1n, 1) + ",\"v2n\":" + num(pm.v2n, 1) + ",\"v3n\":" + num(pm.v3n, 1);
  j += ",\"v12\":" + num(pm.v12, 1) + ",\"v23\":" + num(pm.v23, 1) + ",\"v31\":" + num(pm.v31, 1);
  j += ",\"pa\":" + num(pm.pa, 2) + ",\"pb\":" + num(pm.pb, 2) + ",\"pc\":" + num(pm.pc, 2);
  j += ",\"kwh\":" + num(pm.kwh, 1) + "}";
  sendJson(j);
}

void handleRd() {
  BusLock L(300); if (!L.ok) { sendBusy(); return; }
  if (server.arg("t") == "pm") usePm(); else useInv();
  if (server.arg("t") != "pm" && B().parKind == 8) {               // Danfoss FC: đọc thông số theo số
    int32_t v = 0; uint8_t rc = fcParRd(server.arg("a").toInt(), server.arg("i").toInt(), v);
    sendJson("{\"ok\":" + String(rc == 0 ? "true" : "false") + ",\"rc\":" + jstr(rcText(rc).c_str()) + ",\"fc\":1,\"v\":[" + String(v) + "]}");
    return;
  }
  uint16_t a = server.arg("a").toInt();
  uint8_t n = constrain(server.arg("n").toInt(), 1, 20);
  uint8_t rc = server.arg("f") == "4" ? node.readInputRegisters(a, n) : node.readHoldingRegisters(a, n);
  String j = "{\"ok\":" + String(rc == 0 ? "true" : "false") + ",\"rc\":" + jstr(rcText(rc).c_str()) + ",\"v\":[";
  if (rc == 0) for (uint8_t i = 0; i < n; i++) { if (i) j += ","; j += String(node.getResponseBuffer(i)); }
  sendJson(j + "]}");
}
void handleWr() {
  BusLock L(300); if (!L.ok) { sendBusy(); return; }
  bool isPm = server.arg("t") == "pm";
  if (!isPm && blockedRO()) { sendJson("{\"ok\":false,\"rc\":\"Dang CHI DOC - khong ghi\"}"); return; }
  if (isPm) usePm(); else useInv();
  if (!isPm && B().parKind == 8) {                                  // Danfoss FC: ghi thông số (RAM + EEPROM)
    uint8_t rc = fcParWr(server.arg("a").toInt(), server.arg("i").toInt(), server.arg("v").toInt());
    LOG.println("FC ghi " + server.arg("v") + " -> " + server.arg("a") + ": " + rcText(rc));
    sendJson("{\"ok\":" + String(rc == 0 ? "true" : "false") + ",\"rc\":" + jstr(rcText(rc).c_str()) + "}");
    return;
  }
  uint16_t a = server.arg("a").toInt();
  long v = server.arg("v").toInt();
  uint8_t rc;
  if (server.arg("w") == "1") {                  // 32 bit (Danfoss)
    node.setTransmitBuffer(0, (uint32_t)v >> 16);
    node.setTransmitBuffer(1, (uint32_t)v & 0xFFFF);
    rc = node.writeMultipleRegisters(a, 2);
  } else rc = node.writeSingleRegister(a, (uint16_t)v);
  LOG.println("Ghi " + String(v) + " -> " + String(a) + ": " + rcText(rc));
  sendJson("{\"ok\":" + String(rc == 0 ? "true" : "false") + ",\"rc\":" + jstr(rcText(rc).c_str()) + "}");
}


void handleBkStart() { BusLock L(3000);
  String e = jobStart(server.arg("type"), server.arg("name"));
  if (!e.length()) job.full = server.arg("all") == "1";
  sendJson(e.length() ? "{\"ok\":false,\"err\":" + jstr(e.c_str()) + "}" : String("{\"ok\":true}"));
}
void handleBkStatus() {
  sendJson("{\"on\":" + String(job.on ? "true" : "false") + ",\"type\":" + String(job.type) + ",\"i\":" + String(job.i) +
           ",\"total\":" + String(job.total) + ",\"ok\":" + String(job.ok) + ",\"diff\":" + String(job.diff) +
           ",\"fail\":" + String(job.fail) + ",\"msg\":" + jstr(job.msg.c_str()) + ",\"diffs\":[" + job.diffs + "]}");
}
void handleBkList() {
  String j = "{\"fs\":" + String(fsOk ? "true" : "false") + ",\"files\":[";
  if (fsOk) {
    File root = LittleFS.open("/bk");
    bool first = true;
    for (File f = root ? root.openNextFile() : File(); f; f = root.openNextFile()) {
      String fn = f.name();
      if (fn.lastIndexOf('/') >= 0) fn = fn.substring(fn.lastIndexOf('/') + 1);
      if (!fn.endsWith(".csv")) { f.close(); continue; }
      String l = f.readStringUntil('\n');
      size_t fsz = f.size();
      f.close();
      int br = -1; long n = 0;
      if (l.startsWith("#MODBUS-TOOL,")) {
        int c1 = l.indexOf(','), c2 = l.indexOf(',', c1 + 1), c3 = l.lastIndexOf(',');
        br = l.substring(c1 + 1, c2).toInt(); n = l.substring(c3 + 1).toInt();
      }
      if (!first) j += ",";
      first = false;
      j += "{\"name\":" + jstr(fn.substring(0, fn.length() - 4).c_str()) +
           ",\"brand\":" + jstr(br >= 0 && br < BRAND_COUNT ? BRANDS[br].name : "?") +
           ",\"bi\":" + String(br) + ",\"n\":" + String(n) + ",\"kb\":" + String(fsz / 1024.0, 1) + "}";
    }
  }
  sendJson(j + "]}");
}
void handleBkDl() {
  File f = LittleFS.open(bkPath(server.arg("name")), "r");
  if (!f) { server.send(404, "text/plain", "Khong co file"); return; }
  server.sendHeader("Content-Disposition", "attachment; filename=\"" + sanitize(server.arg("name")) + ".csv\"");
  server.streamFile(f, "text/csv");
  f.close();
}
void handleBkDel() { BusLock L(3000); if (fsOk) LittleFS.remove(bkPath(server.arg("name"))); sendJson("{\"ok\":true}"); }


// =====================================================================
//  CHẨN ĐOÁN LỖI: đọc lỗi hiện tại + lịch sử lỗi + từ cảnh báo theo hãng.
//  Trang web dịch mã ra tên lỗi, nhóm nguyên nhân và cách kiểm tra.
// =====================================================================
String rdJ(uint16_t a, bool w) { int32_t x; uint8_t r; return rdVal(a, w, x, r) ? String(x) : String("null"); }

void handleDiag() {
  BusLock L(300); if (!L.ok) { sendBusy(); return; }
  if (job.on || sc.on) { sendJson("{\"ok\":false,\"rc\":\"Dang chay tac vu khac\",\"k\":0,\"r\":{}}"); return; }
  useInv();
  const Brand& b = B();
  uint8_t k = b.parKind;
  pollInv();
  String j = "{\"ok\":" + String(inv.ok ? "true" : "false") + ",\"rc\":" + jstr(rcText(inv.rc).c_str()) +
             ",\"k\":" + String(k) + ",\"brand\":" + jstr(b.name) + ",\"id\":" + String(cfg.inv.id) +
             ",\"fout\":" + num(inv.fOut, 2) + ",\"fcmd\":" + num(inv.fCmd, 2) + ",\"iout\":" + num(inv.iOut, 2) +
             ",\"vdc\":" + num(inv.vDc, 1) + ",\"vout\":" + num(inv.vOut, 1) + ",\"r\":{";
  if (inv.ok) {
    switch (k) {
      case 1:   // Delta VFD-M: 2100H lỗi hiện tại, P73..P75 lịch sử (địa chỉ = số P, giả định)
        j += "\"cur\":" + rdJ(0x2100, false) + ",\"h\":[" + rdJ(73, false) + "," + rdJ(74, false) + "," + rdJ(75, false) + "]";
        break;
      case 2:   // Fuji: M16..M19 lịch sử lỗi (0810h..0813h), M14 trạng thái
        j += "\"h\":[" + rdJ(0x0810, false) + "," + rdJ(0x0811, false) + "," + rdJ(0x0812, false) + "," + rdJ(0x0813, false) +
             "],\"st\":" + rdJ(0x080E, false);
        break;
      case 3:   // Yaskawa: 0020H trạng thái, 0021H bit lỗi, 007FH cảnh báo, 0080H/0081H lỗi hiện tại/trước (giả định)
        j += "\"st\":" + rdJ(0x0020, false) + ",\"bits\":" + rdJ(0x0021, false) + ",\"alm\":" + rdJ(0x007F, false) +
             ",\"h\":[" + rdJ(0x0080, false) + "," + rdJ(0x0081, false) + "]";
        break;
      case 9:   // Toshiba: FC90 lỗi hiện tại, FE10..FE13 lỗi cũ (E6581913 mục 8.2)
        j += "\"cur\":" + rdJ(0xFC90, false) + ",\"h\":[" + rdJ(0xFE10, false) + "," + rdJ(0xFE11, false) + "," + rdJ(0xFE12, false) + "," + rdJ(0xFE13, false) + "]";
        break;
      case 4: { // Mitsubishi: 40009 trạng thái, 40501..40508 lịch sử lỗi
        j += "\"st\":" + rdJ(8, false) + ",\"h\":[";
        for (uint8_t i = 0; i < 8; i++) { if (i) j += ","; j += rdJ(500 + i, false); }
        j += "]";
      } break;
      case 5:   // Danfoss VLT 2800: 538 alarm word, 540 warning word
        j += "\"aw\":" + rdJ(5379, true) + ",\"ww\":" + rdJ(5399, true);
        break;
      case 6:   // Danfoss FC: 16-90 alarm word, 16-92 warning word, 16-03 status word
        j += "\"aw\":" + rdJ(16899, true) + ",\"ww\":" + rdJ(16919, true) + ",\"st\":" + rdJ(16029, false);
        break;
      case 10:  // PowerFlex 525: b007..b009 mã lỗi 1..3, 2100H bit7 = có lỗi
      case 7:   // PowerFlex 4: d007..d009 mã lỗi 1..3, 2100h logic status (bit7 = có lỗi)
        j += "\"st\":" + rdJ(0x2100, false) + ",\"h\":[" + rdJ(7, false) + "," + rdJ(8, false) + "," + rdJ(9, false) + "]";
        break;
    }
  }
  sendJson(j + "}}");
}

void handleCmd()  { BusLock L(300); if (!L.ok) { sendBusy(); return; } invCmd(server.arg("c")); handleInv(); }
void handleFreq() { BusLock L(300); if (!L.ok) { sendBusy(); return; } invFreq(server.arg("hz").toFloat()); handleInv(); }

void handleScanStart() { BusLock L(3000);
  if (job.on) { sendJson("{\"ok\":false}"); return; }
  sc = Scan();
  sc.bMask = server.arg("bm").toInt() & 0x1F;
  sc.fMask = server.arg("fm").toInt() & 0x0F;
  sc.idFrom = constrain(server.arg("from").toInt(), 1, 247);
  sc.idTo = constrain(server.arg("to").toInt(), sc.idFrom, 247);
  sc.stopOnFind = server.arg("sof") != "0";
  uint8_t nb = 0, nf = 0;
  for (uint8_t i = 0; i < 5; i++) nb += sc.bMask >> i & 1;
  for (uint8_t i = 0; i < 4; i++) nf += sc.fMask >> i & 1;
  sc.total = (uint16_t)nb * nf * (sc.idTo - sc.idFrom + 1);
  sc.id = sc.idFrom;
  sc.on = sc.total > 0 && firstCombo();
  devMode = 'n';
  sendJson("{\"ok\":true}");
}
void handleScanStop() { BusLock L(3000); if (sc.on) curBaud = 0; sc.on = false; sendJson("{\"ok\":true}"); }

// Kiểm tra khung thô với cài đặt biến tần hiện tại: xem byte gửi đi / nhận về
void handleRawTest() {
  BusLock L(300); if (!L.ok) { sendBusy(); return; }
  if (sc.on || job.on) { sendJson("{\"ok\":false,\"msg\":\"Dang do/sao luu\"}"); return; }
  useInv();
  const Brand& b = B();
  uint16_t a = b.indiv ? b.aFout : b.monStart;
  uint16_t c = b.indiv ? (b.wide32 ? 2 : 1) : b.monCount;
  String tx1, rx1, tx2, rx2; uint8_t e1 = 0, e2 = 0;
  uint8_t r1 = rawRead(cfg.inv.id, 0x0000, 1, cfg.inv.baud, &tx1, &rx1, &e1);
  delay(30);
  uint8_t r2 = rawRead(cfg.inv.id, a, c, cfg.inv.baud, &tx2, &rx2, &e2);
  char ab[8]; sprintf(ab, "%04X", a);
  String j = "{\"ok\":true,\"t\":[{\"name\":\"Thanh ghi 0000H x1 (giong do tim)\",\"r\":" + String(r1) + ",\"e\":" + String(e1) +
             ",\"tx\":\"" + tx1 + "\",\"rx\":\"" + rx1 + "\"},{\"name\":\"Thanh ghi giam sat " + String(ab) + "H x" + String(c) +
             " (" + b.name + ")\",\"r\":" + String(r2) + ",\"e\":" + String(e2) + ",\"tx\":\"" + tx2 + "\",\"rx\":\"" + rx2 + "\"}]}";
  sendJson(j);
}
// /api/fc?a=ID&f=1&b=9600&p=640&i=0   f=1: địa chỉ kiểu Danfoss (0x80+ID), f=0: kiểu USS (ID)
void handleFc() {
  BusLock L(300); if (!L.ok) { sendBusy(); return; }
  if (sc.on || job.on) { sendJson("{\"ok\":false,\"msg\":\"Dang do/sao luu\"}"); return; }
  uint8_t id = constrain(server.arg("a").toInt(), 0, 126);
  bool dan = server.arg("f") != "0";
  uint32_t baud = server.hasArg("b") ? server.arg("b").toInt() : 9600; if (baud < 300) baud = 9600;
  uint16_t pnu = server.hasArg("p") ? server.arg("p").toInt() : 640;
  uint16_t ind = server.arg("i").toInt();
  uint8_t adr = dan ? (0x80 | id) : (id & 0x1F);
  int32_t v = 0; uint8_t ak = 0; uint16_t stw = 0, mav = 0; String tx, rx;
  uint8_t r = fcRead(adr, pnu, ind, baud, &v, &ak, &stw, &mav, &tx, &rx);
  String j = "{\"ok\":true,\"r\":" + String(r) + ",\"ak\":" + String(ak) + ",\"v\":" + String(v) +
             ",\"stw\":" + String(stw) + ",\"mav\":" + String(mav) + ",\"tx\":\"" + tx + "\",\"rx\":\"" + rx + "\"}";
  sendJson(j);
}
void handleScanStatus() {
  String j = "{\"on\":" + String(sc.on ? "true" : "false") + ",\"done\":" + String(sc.done) + ",\"total\":" + String(sc.total) +
             ",\"baud\":" + String(SCAN_BAUDS[sc.bi > 4 ? 4 : sc.bi]) + ",\"fr\":" + String(sc.fi) + ",\"id\":" + String(sc.id) +
             ",\"found\":[" + sc.found + "]}";
  sendJson(j);
}


// =====================================================================
//  ĐIỀU KHIỂN QUA SERIAL (máy tính, Serial Monitor 115200, chọn "Newline")
//  Gõ "help" để xem lệnh. Dùng song song được với trang web.
// =====================================================================
bool autoPrint = false;
uint32_t lastAuto = 0;

void printHelp() {
  LOG.println(F("------------- LENH SERIAL -------------"));
  LOG.println(F(" ?            doc trang thai bien tan 1 lan"));
  LOG.println(F(" auto 1 / 0   bat / tat tu in trang thai moi giay"));
  LOG.println(F(" r  v  s  x   chay thuan / chay nghich / dung / reset loi"));
  LOG.println(F(" f30          dat 30 Hz"));
  LOG.println(F(" cfg          xem ket noi hien tai"));
  LOG.println(F(" brands       danh sach hang (so thu tu)"));
  LOG.println(F(" brand 3      chon hang so 3 (tu dien baud/khung mac dinh)"));
  LOG.println(F(" id 5         dat Slave ID"));
  LOG.println(F(" baud 9600    dat toc do"));
  LOG.println(F(" fr 1         khung: 0=8N1 1=8N2 2=8E1 3=8O1"));
  LOG.println(F(" ro 1 / ro 0  bat / tat CHI DOC"));
  LOG.println(F(" p H30        doc thong so theo ma cua hang"));
  LOG.println(F(" p H30=8      ghi thong so"));
  LOG.println(F(" rd 2100H 7   doc 7 thanh ghi tu dia chi 2100H"));
  LOG.println(F(" wr 2001H 3000  ghi 1 thanh ghi"));
  LOG.println(F(" scan         do ID 1-32 o baud/khung hien tai"));
  LOG.println(F(" scan all     do ID 1-32, baud 9600+19200, ca 4 khung"));
  LOG.println(F(" pm           doc dong ho dien 1 lan"));
  LOG.println(F("---------------------------------------"));
}

long parseNum(String t) {              // 2001H, 0x2001 hoặc 8193
  t.trim(); t.toUpperCase();
  if (t.endsWith("H")) return strtol(t.substring(0, t.length() - 1).c_str(), nullptr, 16);
  if (t.startsWith("0X")) return strtol(t.substring(2).c_str(), nullptr, 16);
  return t.toInt();
}

int fujiGroup(char g) {
  switch (g) { case 'F': return 0; case 'E': return 1; case 'C': return 2; case 'P': return 3; case 'H': return 4;
    case 'A': return 5; case 'O': return 6; case 'S': return 7; case 'M': return 8; case 'R': return 0x0A;
    case 'J': return 0x0D; case 'Y': return 0x0E; case 'W': return 0x0F; case 'X': return 0x10; case 'Z': return 0x11;
    case 'B': return 0x12; case 'D': return 0x13; default: return -1; }
}

// Đổi mã thông số -> địa chỉ, giống trang web. Trả -1 nếu không hợp lệ.
long parAddrC(String code, bool& wide) {
  code.trim(); code.toUpperCase(); code.replace(" ", "");
  wide = false;
  String n = code;
  if (n.startsWith("PR.")) n = n.substring(3); else if (n.startsWith("PR")) n = n.substring(2);
  switch (B().parKind) {
    case 1: if (n.startsWith("P")) n = n.substring(1); return n.toInt();                 // Delta Pnn
    case 2: { int g = fujiGroup(code.charAt(0)); if (g < 0) return -1;                    // Fuji
              return ((long)g << 8) | code.substring(1).toInt(); }
    case 3: return strtol(code.endsWith("H") ? code.substring(0, code.length() - 1).c_str() : code.c_str(), nullptr, 16); // Yaskawa hex
    case 4: { if (n.startsWith("P")) n = n.substring(1); long pr = n.toInt(); return pr >= 1000 ? 3999 + pr : 999 + pr; }   // Mitsubishi
    case 5: wide = true; return code.toInt() * 10 - 1;                                   // Danfoss VLT 2800
    case 6: { wide = true; int d = code.indexOf('-');                                      // Danfoss FC: 16-13
              long pn = d > 0 ? code.substring(0, d).toInt() * 100 + code.substring(d + 1).toInt() : code.toInt();
              return pn * 10 - 1; }
    case 7: { char c0 = code.charAt(0); return (c0 == 'D' || c0 == 'P' || c0 == 'A') ? code.substring(1).toInt() : code.toInt(); } // PowerFlex
    case 10: { char c0 = code.charAt(0); return strchr("BPTCLDAF", c0) && c0 ? code.substring(1).toInt() : code.toInt(); }   // PF525 b001 / A431
    case 9: return strtol(code.startsWith("F") ? code.substring(1).c_str() : code.c_str(), nullptr, 16);   // Toshiba F260 / 0009
    default: return parseNum(code);
  }
}

void printInv() {
  pollInv();
  if (!inv.ok) { LOG.println("Bien tan: " + rcText(inv.rc)); return; }
  LOG.printf("%s ID%u | Fra=%s Hz  Fdat=%s Hz  I=%s A  Ura=%s V  Udc=%s V  Loi=%lu  TT=",
    B().name, cfg.inv.id, num(inv.fOut, 2).c_str(), num(inv.fCmd, 2).c_str(), num(inv.iOut, 2).c_str(),
    num(inv.vOut, 1).c_str(), num(inv.vDc, 1).c_str(), (unsigned long)inv.err);
  LOG.println(String(inv.status, BIN));
}

void printCfg() {
  const char* FRN[] = {"8N1", "8N2", "8E1", "8O1"};
  LOG.printf("Bien tan: [%u] %s, ID %u, %lu, %s, %s\n", cfg.inv.brand, B().name, cfg.inv.id,
    (unsigned long)cfg.inv.baud, FRN[cfg.inv.fr], cfg.inv.ro ? "CHI DOC" : "DUOC DIEU KHIEN");
  LOG.printf("Dong ho : %s, ID %u, %lu, %s%s\n", M().name, cfg.pm.id, (unsigned long)cfg.pm.baud, FRN[cfg.pm.fr], (cfg.pm.ro & 1) ? ", tru 1" : "");
  LOG.println(String("Cai tren thiet bi: ") + B().note);
}

void applyInvCfg() { saveCfg(); inv = InvStatus(); danCtw = DAN_STOP; danRef = 0; printCfg(); }

void handleSerial() {
  if (!LOG.available()) return;
  String line = LOG.readStringUntil('\n');
  line.trim();
  if (!line.length()) return;
  String cmd = line, arg = "";
  int sp = line.indexOf(' ');
  if (sp > 0) { cmd = line.substring(0, sp); arg = line.substring(sp + 1); arg.trim(); }
  cmd.toLowerCase();

  if (cmd == "help" || cmd == "h") { printHelp(); return; }
  if (cmd == "?") { printInv(); return; }
  if (cmd == "auto") { autoPrint = arg.toInt() == 1; LOG.println(autoPrint ? "Tu in: BAT" : "Tu in: TAT"); return; }
  if (cmd == "r" || cmd == "v" || cmd == "s" || cmd == "x") {
    invCmd(cmd == "r" ? "fwd" : cmd == "v" ? "rev" : cmd == "s" ? "stop" : "reset");
    LOG.println(lastMsg); return;
  }
  if (cmd.charAt(0) == 'f' && cmd.length() > 1 && isDigit(cmd.charAt(1))) {
    invFreq(cmd.substring(1).toFloat()); LOG.println(lastMsg); return;
  }
  if (cmd == "cfg") { printCfg(); return; }
  if (cmd == "brands") {
    for (uint8_t i = 0; i < BRAND_COUNT; i++) LOG.printf(" %u = %s\n", i, BRANDS[i].name);
    return;
  }
  if (cmd == "brand") {
    uint8_t b = arg.toInt();
    if (b >= BRAND_COUNT) { LOG.println("So hang khong hop le, go 'brands'"); return; }
    cfg.inv.brand = b; cfg.inv.baud = BRANDS[b].defBaud; cfg.inv.fr = BRANDS[b].defFr;
    applyInvCfg(); return;
  }
  if (cmd == "id")   { cfg.inv.id = constrain(arg.toInt(), 1, 247); applyInvCfg(); return; }
  if (cmd == "baud") { long b = arg.toInt(); if (b >= 1200 && b <= 115200) cfg.inv.baud = b; applyInvCfg(); return; }
  if (cmd == "fr")   { cfg.inv.fr = constrain(arg.toInt(), 0, 3); applyInvCfg(); return; }
  if (cmd == "ro")   { cfg.inv.ro = arg.toInt() ? 1 : 0; applyInvCfg(); return; }

  if (cmd == "p") {                      // p H30   hoặc   p H30=8
    int eq = arg.indexOf('=');
    String code = eq > 0 ? arg.substring(0, eq) : arg;
    bool wide; long a = parAddrC(code, wide);
    if (a < 0 || a > 0xFFFF) { LOG.println("Ma khong hop le cho hang nay"); return; }
    useInv();
    if (eq > 0) {
      if (blockedRO()) { LOG.println(lastMsg); return; }
      long v = arg.substring(eq + 1).toInt();
      uint8_t rc;
      if (wide) { node.setTransmitBuffer(0, (uint32_t)v >> 16); node.setTransmitBuffer(1, (uint32_t)v & 0xFFFF);
                  rc = node.writeMultipleRegisters(a, 2); }
      else rc = node.writeSingleRegister(a, (uint16_t)v);
      LOG.printf("Ghi %s (dia chi %04lXH) = %ld: %s\n", code.c_str(), a, v, rcText(rc).c_str());
    } else {
      uint8_t rc = node.readHoldingRegisters(a, wide ? 2 : 1);
      if (rc) { LOG.printf("%s (dia chi %04lXH): %s\n", code.c_str(), a, rcText(rc).c_str()); return; }
      long v = wide ? (long)(((uint32_t)node.getResponseBuffer(0) << 16) | node.getResponseBuffer(1)) : node.getResponseBuffer(0);
      LOG.printf("%s (dia chi %04lXH) = %ld (hex %lX)\n", code.c_str(), a, v, (unsigned long)v);
    }
    return;
  }
  if (cmd == "rd") {                     // rd 2100H 7
    int sp2 = arg.indexOf(' ');
    long a = parseNum(sp2 > 0 ? arg.substring(0, sp2) : arg);
    uint8_t n = sp2 > 0 ? constrain(arg.substring(sp2 + 1).toInt(), 1, 20) : 1;
    useInv();
    uint8_t rc = node.readHoldingRegisters(a, n);
    if (rc) { LOG.println(rcText(rc)); return; }
    for (uint8_t i = 0; i < n; i++)
      LOG.printf("  %04lXH (%ld) = %u (hex %04X)\n", a + i, a + i, node.getResponseBuffer(i), node.getResponseBuffer(i));
    return;
  }
  if (cmd == "wr") {                     // wr 2001H 3000
    if (blockedRO()) { LOG.println(lastMsg); return; }
    int sp2 = arg.indexOf(' ');
    if (sp2 < 0) { LOG.println("Cu phap: wr <dia chi> <gia tri>"); return; }
    long a = parseNum(arg.substring(0, sp2));
    long v = parseNum(arg.substring(sp2 + 1));
    useInv();
    LOG.printf("Ghi %ld vao %04lXH: %s\n", v, a, rcText(node.writeSingleRegister(a, (uint16_t)v)).c_str());
    return;
  }
  if (cmd == "scan") {
    sc = Scan();
    sc.idFrom = 1; sc.idTo = 32; sc.id = 1;
    if (arg == "all") { sc.bMask = (1 << 2) | (1 << 3); sc.fMask = 0x0F; }
    else {
      uint8_t bi = 2; for (uint8_t i = 0; i < 5; i++) if (SCAN_BAUDS[i] == cfg.inv.baud) bi = i;
      sc.bMask = 1 << bi; sc.fMask = 1 << cfg.inv.fr;
    }
    uint8_t nb = 0, nf = 0;
    for (uint8_t i = 0; i < 5; i++) nb += sc.bMask >> i & 1;
    for (uint8_t i = 0; i < 4; i++) nf += sc.fMask >> i & 1;
    sc.total = (uint16_t)nb * nf * 32;
    sc.on = firstCombo();
    devMode = 'n'; autoPrint = false;
    LOG.printf("Dang do %u lan thu... (ket qua in ra khi tim thay)\n", sc.total);
    return;
  }
  if (cmd == "pm") {
    pollPm();
    if (!pm.ok) { LOG.println(String(M().name) + ": " + rcText(pm.rc)); return; }
    LOG.printf("%s | F=%s Hz  Uln=%s V  Ull=%s V  I=%s A  P=%s kW  PF=%s  kWh=%s\n", M().name,
      num(pm.hz, 2).c_str(), num(pm.vlnAvg, 1).c_str(), num(pm.vllAvg, 1).c_str(),
      num(pm.iAvg, 2).c_str(), num(pm.pKw, 3).c_str(), num(pm.pf, 3).c_str(), num(pm.kwh, 1).c_str());
    return;
  }
  LOG.println("Khong hieu lenh. Go 'help'");
}

// =====================================================================
// Nhân 0: toàn bộ việc dùng đường 485 (đọc định kỳ, dò tìm, sao lưu, lệnh Serial)
#define SN_LOCK BusLock L(300); if (!L.ok) { sendBusy(); return; }
// =====================================================================
//  NGHE LÉN ĐƯỜNG 485  (CHỈ NHẬN - KHÔNG GỬI BẤT KỲ BYTE NÀO)
//  Gắn song song A/B vào đường dây đang chạy (PLC <-> biến tần) để xem master hỏi gì, slave trả lời gì.
//  Nhận dạng: Modbus RTU (FC01-06, 15, 16, lỗi) theo CRC, Danfoss FC protocol (STX 02, LGE, BCC).
//  Ghép câu hỏi - câu trả lời, thống kê: số lần, chu kỳ hỏi, thời gian trả lời, giá trị, min/max, số lần đổi.
// =====================================================================
struct SnItem {
  uint8_t proto;             // 1 = Modbus, 2 = Danfoss FC
  uint8_t id, fc;            // Modbus: function code. FC: 0x50 lệnh master (CTW/REF), 0x51 trả lời (STW/MAV), 0x60 đọc thông số, 0x61 ghi thông số
  uint16_t addr, cnt;        // Modbus: địa chỉ + số thanh ghi. FC: số thông số + index
  uint32_t n, firstT, lastT;
  int32_t v[4]; uint8_t nv;
  int32_t mn, mx; uint16_t chg;
  uint32_t latSum; uint16_t latN;
  uint32_t req, miss;        // số câu hỏi, số câu hỏi không có trả lời
};
const uint8_t SN_MAX = 40, SN_LOG = 40;
SnItem snI[SN_MAX]; uint8_t snN = 0;
char snLog[SN_LOG][150]; uint8_t snLp = 0; uint16_t snLc = 0;
uint8_t snBuf[300]; uint16_t snLen = 0;
uint32_t snLastByte = 0, snT0 = 0, snBytes = 0, snOk = 0, snBad = 0;
bool snOn = false; uint32_t snBaud = 9600; uint8_t snFr = 0, snProto = 0;   // snProto: 0 tự nhận, 1 Modbus, 2 FC
struct { bool on; uint8_t id, fc; uint16_t addr, cnt; uint32_t t; uint8_t raw[8]; } snReq = {};
void snRkReset();
struct { bool on; uint8_t adr; uint8_t ak; uint16_t pnu, ind; uint32_t t; } snFq = {};

void snReset() {
  snN = 0; snLp = 0; snLc = 0; snLen = 0; snBytes = snOk = snBad = 0; snReq.on = false; snFq.on = false; snT0 = millis(); snRkReset();
}
void snAddLog(const String& s) {
  snprintf(snLog[snLp], sizeof(snLog[0]), "%7.2f %s", (millis() - snT0) / 1000.0, s.c_str());
  snLp = (snLp + 1) % SN_LOG; if (snLc < SN_LOG) snLc++;
}
String snHex(const uint8_t* d, uint16_t n, uint16_t maxN = 12) {
  String h; char b[4]; for (uint16_t i = 0; i < n && i < maxN; i++) { sprintf(b, "%02X ", d[i]); h += b; }
  if (n > maxN) h += "..";
  h.trim(); return h;
}
SnItem* snGet(uint8_t proto, uint8_t id, uint8_t fc, uint16_t addr, uint16_t cnt) {
  for (uint8_t i = 0; i < snN; i++) { SnItem& x = snI[i]; if (x.proto == proto && x.id == id && x.fc == fc && x.addr == addr && x.cnt == cnt) return &x; }
  if (snN >= SN_MAX) return nullptr;
  SnItem& x = snI[snN++]; memset(&x, 0, sizeof(x));
  x.proto = proto; x.id = id; x.fc = fc; x.addr = addr; x.cnt = cnt; x.firstT = millis(); x.mn = INT32_MAX; x.mx = INT32_MIN;
  return &x;
}
void snPut(SnItem* x, const int32_t* v, uint8_t nv, int32_t lat) {
  if (!x) return;
  if (x->n && nv && (x->nv != nv || memcmp(x->v, v, 4 * min((uint8_t)4, nv)) != 0)) x->chg++;
  x->n++; x->lastT = millis();
  x->nv = min((uint8_t)4, nv); for (uint8_t i = 0; i < x->nv; i++) x->v[i] = v[i];
  if (nv) { if (v[0] < x->mn) x->mn = v[0]; if (v[0] > x->mx) x->mx = v[0]; }
  if (lat >= 0) { x->latSum += lat; x->latN++; }
}
bool snCrcOk(const uint8_t* d, uint16_t n) { if (n < 4 || n > 255) return false; uint16_t c = crc16(d, n - 2); return d[n - 2] == (c & 0xFF) && d[n - 1] == (c >> 8); }

// Modbus: trả về số byte của khung hợp lệ ở đầu bộ đệm, 0 = chưa đủ byte, -1 = không phải khung
int snModbus(const uint8_t* b, uint16_t n) {
  if (n < 4) return 0;
  uint8_t id = b[0], fc = b[1];
  if (id == 0 || id > 247) return -1;
  if (fc & 0x80) { if (n < 5) return 0; return snCrcOk(b, 5) ? 5 : -1; }
  bool need = false;
  auto tryLen = [&](uint16_t L) -> bool { if (L > 255) return false; if (n < L) { need = true; return false; } return snCrcOk(b, L); };
  int found = -1; bool isReq = false;
  switch (fc) {
    case 1: case 2: case 3: case 4:
      if (tryLen(8)) { found = 8; isReq = true; }
      else if (n >= 3 && tryLen(5 + b[2])) { found = 5 + b[2]; }
      break;
    case 5: case 6: if (tryLen(8)) { found = 8; isReq = true; } break;
    case 15: case 16:
      if (n >= 7 && tryLen(9 + b[6])) { found = 9 + b[6]; isReq = true; }
      else if (tryLen(8)) { found = 8; }
      break;
    default: return -1;
  }
  if (found < 0) return need ? 0 : -1;
  uint32_t now = millis();
  int32_t lat = snReq.on ? (int32_t)(now - snReq.t) : -1;
  char t[24];
  if (fc & 0x80) return found;
  if ((fc == 5 || fc == 6) && snReq.on && snReq.id == id && snReq.fc == fc && memcmp(snReq.raw, b, 8) == 0 && lat < 500) {
    snReq.on = false; snAddLog("<- ID " + String(id) + " xac nhan ghi (" + String(lat) + " ms)");
    for (uint8_t i = 0; i < snN; i++) if (snI[i].proto == 1 && snI[i].id == id && snI[i].fc == fc && snI[i].addr == ((b[2] << 8) | b[3])) { snI[i].latSum += lat; snI[i].latN++; }
    return found;
  }
  if (isReq) {
    uint16_t a = (b[2] << 8) | b[3], c = (b[4] << 8) | b[5];
    if (snReq.on && snReq.fc <= 4) { SnItem* px = snGet(1, snReq.id, snReq.fc, snReq.addr, snReq.cnt); if (px) px->miss++; }   // câu trước không ai trả lời
    if (fc <= 4) { SnItem* nx = snGet(1, id, fc, a, c); if (nx) { nx->req++; nx->lastT = now; if (!nx->n) nx->firstT = now; } }
    snReq.on = true; snReq.id = id; snReq.fc = fc; snReq.addr = a; snReq.cnt = c; snReq.t = now; memcpy(snReq.raw, b, 8);
    sprintf(t, "%04XH", a);
    if (fc <= 4) { snAddLog("-> ID " + String(id) + " doc FC0" + String(fc) + " " + t + " x" + String(c)); }
    else if (fc == 5 || fc == 6) {
      int32_t v = c; snPut(snGet(1, id, fc, a, 1), &v, 1, -1);
      char vv[8]; sprintf(vv, "%04XH", c); snAddLog("-> ID " + String(id) + " GHI FC0" + String(fc) + " " + t + " = " + String(c) + " (" + vv + ")");
    } else {
      int32_t v[4]; uint8_t nv = 0; for (uint8_t i = 0; i < c && nv < 4 && 7 + 2 * i + 1 < found - 2; i++) v[nv++] = (b[7 + 2 * i] << 8) | b[8 + 2 * i];
      snPut(snGet(1, id, fc, a, c), v, nv, -1);
      String s = "-> ID " + String(id) + " GHI FC" + String(fc) + " " + t + " x" + String(c) + " =";
      for (uint8_t i = 0; i < nv; i++) s += " " + String(v[i]);
      snAddLog(s);
    }
    return found;
  }
  // câu trả lời đọc (FC01-04) hoặc xác nhận FC15/16
  if (fc <= 4) {
    if (snReq.on && snReq.id == id && snReq.fc == fc) {
      int32_t v[4]; uint8_t nv = 0;
      if (fc >= 3) for (uint8_t i = 0; i + 1 < b[2] && nv < 4; i += 2) v[nv++] = (int32_t)((b[3 + i] << 8) | b[4 + i]);
      else for (uint8_t i = 0; i < b[2] && nv < 4; i++) v[nv++] = b[3 + i];
      snPut(snGet(1, id, fc, snReq.addr, snReq.cnt), v, nv, lat);
      String s = "<- ID " + String(id) + " (" + String(lat) + " ms):";
      for (uint8_t i = 0; i < nv; i++) s += " " + String(v[i]);
      if (b[2] > 8) s += " ..";
      snAddLog(s);
      snReq.on = false;
    } else snAddLog("<- ID " + String(id) + " tra loi FC0" + String(fc) + " (khong thay cau hoi) " + snHex(b, found));
  } else {
    if (snReq.on && snReq.id == id) { for (uint8_t i = 0; i < snN; i++) if (snI[i].proto == 1 && snI[i].id == id && snI[i].fc == fc && snI[i].addr == snReq.addr) { snI[i].latSum += lat; snI[i].latN++; } snReq.on = false; }
    snAddLog("<- ID " + String(id) + " xac nhan ghi FC" + String(fc) + (lat >= 0 ? " (" + String(lat) + " ms)" : String("")));
  }
  return found;
}
// Modbus báo lỗi: ghi log riêng (gọi sau khi snModbus nhận khung 5 byte có bit 0x80)
void snModbusExc(const uint8_t* b) {
  snAddLog("<- ID " + String(b[0]) + " BAO LOI FC" + String(b[1] & 0x7F) + " ma " + String(b[2]) +
           (b[2] == 1 ? " (lenh khong ho tro)" : b[2] == 2 ? " (dia chi khong co)" : b[2] == 3 ? " (gia tri sai)" : ""));
  if (snReq.on && snReq.id == b[0]) {
    SnItem* x = snGet(1, b[0], snReq.fc, snReq.addr, snReq.cnt); if (x) { x->n++; x->lastT = millis(); }
    snReq.on = false;
  }
}

// Danfoss FC: STX(02) LGE ADR data BCC. Trả về số byte, 0 = chưa đủ, -1 = không phải
int snFc(const uint8_t* b, uint16_t n) {
  if (b[0] != 0x02) return -1;
  if (n < 2) return 0;
  uint8_t lge = b[1];
  if (lge != 6 && lge != 14 && (lge < 6 || lge > 60)) return -1;
  uint16_t tot = lge + 2; if (n < tot) return 0;
  uint8_t x = 0; for (uint16_t i = 0; i < tot - 1; i++) x ^= b[i];
  if (x != b[tot - 1]) return -1;
  uint8_t adr = b[2], id = adr & 0x7F; if (!(adr & 0x80)) id = adr & 0x1F;
  const uint8_t* d = b + 3;
  uint32_t now = millis();
  bool reply = snFq.on && snFq.adr == adr && (now - snFq.t) < 300;
  int32_t lat = reply ? (int32_t)(now - snFq.t) : -1;
  uint16_t pcd1 = 0, pcd2 = 0; uint16_t pke = 0, ind = 0; uint32_t pwe = 0; uint8_t ak = 0; uint16_t pnu = 0;
  if (lge == 14) { pke = (d[0] << 8) | d[1]; ind = (d[2] << 8) | d[3]; pwe = ((uint32_t)d[4] << 24) | ((uint32_t)d[5] << 16) | (d[6] << 8) | d[7]; pcd1 = (d[8] << 8) | d[9]; pcd2 = (d[10] << 8) | d[11]; ak = pke >> 12; pnu = pke & 0x7FF; }
  else if (lge == 6) { pcd1 = (d[0] << 8) | d[1]; pcd2 = (d[2] << 8) | d[3]; }
  else { snAddLog(String(reply ? "<- " : "-> ") + "FC ID " + String(id) + " khung chu (LGE " + String(lge) + ")"); if (reply) snFq.on = false; else { snFq.on = true; snFq.adr = adr; snFq.t = now; } return tot; }
  char h1[8], h2[8]; sprintf(h1, "%04X", pcd1); sprintf(h2, "%04X", pcd2);
  if (!reply) {
    if (snFq.on) { uint8_t pid = snFq.adr & 0x80 ? snFq.adr & 0x7F : snFq.adr & 0x1F; SnItem* px = snGet(2, pid, 0x51, 0, 0); if (px) px->miss++; }
    { SnItem* rx = snGet(2, id, 0x51, 0, 0); if (rx) rx->req++; }
    int32_t v[2] = { pcd1, pcd2 }; snPut(snGet(2, id, 0x50, 0, 0), v, 2, -1);
    String s = "-> FC ID " + String(id) + " CTW " + h1 + " REF " + h2;
    if (lge == 14 && ak) {
      if (ak == 1) s += " | doc " + String(pnu) + (ind ? "[" + String(ind) + "]" : String(""));
      else if (ak == 2 || ak == 3 || ak == 0xD || ak == 0xE) { int32_t w = (ak == 2 || ak == 0xE) ? (int32_t)(pwe & 0xFFFF) : (int32_t)pwe; snPut(snGet(2, id, 0x61, pnu, ind), &w, 1, -1); s += " | GHI " + String(pnu) + " = " + String(w) + (ak >= 0xD ? " (EEPROM)" : " (RAM)"); }
      else s += " | AK " + String(ak) + " PNU " + String(pnu);
    }
    snAddLog(s);
    snFq.on = true; snFq.adr = adr; snFq.ak = ak; snFq.pnu = pnu; snFq.ind = ind; snFq.t = now;
  } else {
    int32_t v[2] = { pcd1, pcd2 }; snPut(snGet(2, id, 0x51, 0, 0), v, 2, lat);
    String s = "<- FC ID " + String(id) + " (" + String(lat) + " ms) STW " + h1 + " MAV " + h2;
    if (lge == 14 && snFq.ak == 1) {
      if (ak == 7) s += " | " + String(snFq.pnu) + ": loi " + String(pwe & 0xFFFF);
      else { int32_t w = (int32_t)pwe; snPut(snGet(2, id, 0x60, snFq.pnu, snFq.ind), &w, 1, lat); s += " | " + String(snFq.pnu) + " = " + String(w); }
    }
    snAddLog(s);
    snFq.on = false;
  }
  return tot;
}

// RKC (ANSI X3.28) - đồng hồ nhiệt CB/RB/FB...: khung ASCII
//  Hỏi : 04 + địa chỉ 2 số + mã 2 ký tự + 05          Trả lời: 02 + mã + dữ liệu + 03 + BCC
//  Ghi : 04 + địa chỉ + 02 + mã + dữ liệu + 03 + BCC  -> 06 (ACK) / 15 (NAK).  04 đứng riêng = kết thúc
//  Lưu: proto 3, fc 0x70 = đọc (đồng hồ trả lời), 0x71 = HMI GHI; addr = 2 ký tự mã; cnt = số lẻ; v = giá trị x 10^số lẻ
struct { bool on; uint8_t adr; char id[3]; uint32_t t; bool wr; } snRk = {};
void snRkReset() { memset(&snRk, 0, sizeof(snRk)); }
bool snDig(uint8_t c) { return c >= '0' && c <= '9'; }
bool snIdc(uint8_t c) { return (c >= 'A' && c <= 'Z') || snDig(c); }
void snRkVal(const String& d, int32_t& v, uint8_t& dec) { int p = d.indexOf('.'); dec = p < 0 ? 0 : d.length() - p - 1; if (dec > 4) dec = 4; v = lround(d.toFloat() * pow(10, dec)); }
int snRkc(const uint8_t* b, uint16_t n) {
  uint32_t now = millis();
  if (b[0] == 0x06 || b[0] == 0x15) {                          // ACK / NAK
    if (snRk.wr) { snAddLog(String("<- RKC Add ") + snRk.adr + (b[0] == 0x06 ? " ACK (ghi duoc)" : " NAK (TU CHOI ghi)")); snRk.wr = false; }
    return 1;
  }
  if (b[0] == 0x04) {
    if (n < 2) return 0;
    if (!snDig(b[1])) return 1;                                // EOT đứng riêng
    if (n < 4) return 0;
    if (!snDig(b[2])) return -1;
    uint8_t adr = (b[1] - '0') * 10 + (b[2] - '0');
    if (b[3] == 0x02) {                                        // HMI ghi
      uint16_t e = 4; while (e < n && e < 24 && b[e] != 0x03) e++;
      if (e >= 24) return -1; if (e + 1 >= n) return 0;
      uint8_t x = 0; for (uint16_t i = 4; i <= e; i++) x ^= b[i];
      if (x != b[e + 1] || e < 6) return -1;
      String d; for (uint16_t i = 6; i < e; i++) d += (char)b[i];
      int32_t v; uint8_t dec; snRkVal(d, v, dec);
      snPut(snGet(3, adr, 0x71, (b[4] << 8) | b[5], dec), &v, 1, -1);
      snAddLog(String("-> RKC Add ") + adr + " GHI " + (char)b[4] + (char)b[5] + " = " + d);
      snRk.adr = adr; snRk.wr = true; snRk.on = false; snRk.t = now;
      return e + 2;
    }
    if (n < 6) return 0;
    if (!snIdc(b[3]) || !snIdc(b[4]) || b[5] != 0x05) return -1;
    if (snRk.on && now - snRk.t < 3000) { SnItem* px = snGet(3, snRk.adr, 0x70, (snRk.id[0] << 8) | snRk.id[1], 0xFF); if (px) px->miss++; }
    snRk.on = true; snRk.wr = false; snRk.adr = adr; snRk.id[0] = b[3]; snRk.id[1] = b[4]; snRk.t = now;
    return 6;
  }
  if (b[0] == 0x02) {                                          // đồng hồ trả lời
    if (n < 3) return 0;
    if (!snIdc(b[1]) || !snIdc(b[2])) return -1;
    uint16_t e = 3; while (e < n && e < 24 && b[e] != 0x03) e++;
    if (e >= 24) return -1; if (e + 1 >= n) return 0;
    uint8_t x = 0; for (uint16_t i = 1; i <= e; i++) x ^= b[i];
    if (x != b[e + 1]) return -1;
    String d; for (uint16_t i = 3; i < e; i++) d += (char)b[i]; d.trim();
    int32_t v; uint8_t dec; snRkVal(d, v, dec);
    bool paired = snRk.on || (now - snRk.t < 3000);            // sau ACK đồng hồ có thể gửi tiếp mã kế
    uint8_t adr = paired ? snRk.adr : 0xFF;
    int32_t lat = snRk.on ? (int32_t)(now - snRk.t) : -1;
    SnItem* it = snGet(3, adr, 0x70, (b[1] << 8) | b[2], dec);
    if (it && snRk.on) it->req++;
    snPut(it, &v, 1, lat);
    if (snLc < 3 || (it && it->n <= 2)) snAddLog(String("<- RKC Add ") + adr + " " + (char)b[1] + (char)b[2] + " = " + d + (lat >= 0 ? " (" + String(lat) + " ms)" : String("")));
    snRk.on = false; snRk.t = now;
    return e + 2;
  }
  return -1;
}
void sniffStep() {
  if (!snOn) return;
  while (rs485.available() && snLen < sizeof(snBuf)) { snBuf[snLen++] = rs485.read(); snBytes++; snLastByte = millis(); }
  if (snLen >= sizeof(snBuf)) { memmove(snBuf, snBuf + 150, snLen - 150); snLen -= 150; snBad += 150; }
  uint8_t guard = 0;
  while (snLen && guard++ < 30) {
    int r = -1;
    uint8_t c0 = snBuf[0];
    if ((snProto == 0 || snProto == 3) && (c0 == 0x04 || c0 == 0x06 || c0 == 0x15 || (c0 == 0x02 && (snLen < 2 || snIdc(snBuf[1]))))) { r = snRkc(snBuf, snLen); if (r > 0) snOk++; }
    if (r < 0 && (snProto == 0 || snProto == 2) && c0 == 0x02) { r = snFc(snBuf, snLen); if (r > 0) snOk++; }
    if (r < 0 && (snProto == 0 || snProto == 1)) { r = snModbus(snBuf, snLen); if (r > 0) { snOk++; if (snBuf[1] & 0x80) snModbusExc(snBuf); } }
    if (r == 0) {                                     // chưa đủ byte: chờ thêm, quá 300 ms im lặng thì bỏ byte đầu
      if (millis() - snLastByte > 300) r = -1; else break;
    }
    if (r < 0) { memmove(snBuf, snBuf + 1, --snLen); snBad++; continue; }
    memmove(snBuf, snBuf + r, snLen - r); snLen -= r;
  }
}
void snStart(uint32_t baud, uint8_t fr, uint8_t proto) {
  snBaud = baud; snFr = fr > 5 ? 0 : fr; snProto = proto;
  if (rsStarted) rs485.end();
  rsBegin(snBaud, FRAMES[snFr]); rsStarted = true; curBaud = snBaud; curFr = snFr;
  while (rs485.available()) rs485.read();
  snReset(); snOn = true; devMode = 's';
}
void handleSniffStart() {
  SN_LOCK
  sc.on = false; job.on = false;
  snStart(server.hasArg("b") ? server.arg("b").toInt() : 9600, server.arg("f").toInt(), server.arg("p").toInt());
  sendJson("{\"ok\":true}");
}
void handleSniffStop() { SN_LOCK snOn = false; if (devMode == 's') devMode = 'n'; curBaud = 0; sendJson("{\"ok\":true}"); }
String snItemsJson() {
  String j = "[";
  for (uint8_t i = 0; i < snN; i++) {
    const SnItem& x = snI[i]; if (i) j += ",";
    j += "{\"p\":" + String(x.proto) + ",\"id\":" + String(x.id) + ",\"fc\":" + String(x.fc) + ",\"a\":" + String(x.addr) + ",\"c\":" + String(x.cnt) +
         ",\"n\":" + String(x.n) + ",\"dt\":" + String(x.n > 1 ? (x.lastT - x.firstT) / (x.n - 1) : 0) +
         ",\"lat\":" + String(x.latN ? x.latSum / x.latN : -1) + ",\"chg\":" + String(x.chg) + ",\"req\":" + String(x.req) + ",\"miss\":" + String(x.miss) +
         ",\"mn\":" + String(x.n && x.nv ? x.mn : 0) + ",\"mx\":" + String(x.n && x.nv ? x.mx : 0) + ",\"age\":" + String(x.n ? millis() - x.lastT : 0) + ",\"v\":[";
    for (uint8_t k = 0; k < x.nv; k++) { if (k) j += ","; j += String(x.v[k]); }
    j += "]}";
  }
  return j + "]";
}
void handleSniffStatus() {
  SN_LOCK
  String j = "{\"on\":" + String(snOn ? "true" : "false") + ",\"b\":" + String(snBaud) + ",\"f\":" + String(snFr) + ",\"p\":" + String(snProto) +
             ",\"s\":" + String((millis() - snT0) / 1000) + ",\"bytes\":" + String(snBytes) + ",\"ok\":" + String(snOk) + ",\"bad\":" + String(snBad) +
             ",\"items\":" + snItemsJson() + ",\"log\":[";
  for (uint8_t k = 0; k < snLc; k++) { uint8_t i = (snLp + SN_LOG - 1 - k) % SN_LOG; if (k) j += ","; j += jstr(snLog[i]); }
  sendJson(j + "]}");
}
void handleSniffCsv() {
  SN_LOCK
  String c = "#NGHE-485,baud " + String(snBaud) + ",khung " + String(snFr) + ",giay " + String((millis() - snT0) / 1000) + ",khung tot " + String(snOk) + ",byte loi " + String(snBad) + "\n";
  c += "giao thuc,id,loai,dia chi / thong so,so luong / index,so lan,chu ky ms,tra loi ms,so lan doi,min,max,gia tri\n";
  for (uint8_t i = 0; i < snN; i++) {
    const SnItem& x = snI[i];
    c += String(x.proto == 1 ? "Modbus" : (x.proto == 3 ? "RKC" : "FC")) + "," + String(x.id) + "," + String(x.fc) + "," + String(x.addr) + "," + String(x.cnt) + "," + String(x.n) + "," +
         String(x.n > 1 ? (x.lastT - x.firstT) / (x.n - 1) : 0) + "," + String(x.latN ? (long)(x.latSum / x.latN) : -1L) + "," + String(x.chg) + "," +
         String(x.nv ? x.mn : 0) + "," + String(x.nv ? x.mx : 0) + ",";
    for (uint8_t k = 0; k < x.nv; k++) { if (k) c += " "; c += String(x.v[k]); }
    c += "\n";
  }
  c += "\nnhat ky (moi nhat o duoi)\n";
  for (uint8_t k = 0; k < snLc; k++) { uint8_t i = (snLp + SN_LOG - snLc + k) % SN_LOG; c += String(snLog[i]) + "\n"; }
  server.sendHeader("Content-Disposition", "attachment; filename=nghe_485.csv");
  server.send(200, "text/csv", c);
}


// =====================================================================
//  CẬP NHẬT PHẦN MỀM QUA WIFI (OTA): chọn file .bin trên điện thoại / laptop -> ESP tự ghi và khởi động lại
//  Arduino IDE: Sketch -> Export compiled Binary -> lấy file *.ino.<board>.bin trong thư mục sketch
// =====================================================================
String otaMsg; uint32_t otaBytes = 0;
void handleOtaUpload() {
  HTTPUpload& up = server.upload();
  if (up.status == UPLOAD_FILE_START) {
    snOn = false; devMode = 'n'; sc.on = false; job.on = false;      // ngừng mọi việc đọc 485
    otaMsg = ""; otaBytes = 0;
    LOG.println("OTA: bat dau " + up.filename);
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) otaMsg = "Khong du cho / khong bat dau duoc";
  } else if (up.status == UPLOAD_FILE_WRITE) {
    if (!otaMsg.length()) {
      if (otaBytes == 0 && up.currentSize && up.buf[0] != 0xE9) { otaMsg = "File khong phai firmware (.bin)"; Update.end(false); }
      else if (Update.write(up.buf, up.currentSize) != up.currentSize) otaMsg = "Loi ghi flash";
      otaBytes += up.currentSize;
    }
  } else if (up.status == UPLOAD_FILE_END) {
    if (!otaMsg.length() && !Update.end(true)) otaMsg = "Loi ket thuc (file hong / sai board?)";
    LOG.println("OTA: xong " + String(otaBytes) + " byte " + otaMsg);
  } else if (up.status == UPLOAD_FILE_ABORTED) { Update.end(false); otaMsg = "Bi ngat giua chung"; }
}
void handleOtaDone() {
  bool ok = !otaMsg.length() && !Update.hasError() && otaBytes > 0;
  server.sendHeader("Connection", "close");
  sendJson("{\"ok\":" + String(ok ? "true" : "false") + ",\"bytes\":" + String(otaBytes) + ",\"msg\":" + jstr(ok ? "Cap nhat xong, dang khoi dong lai..." : otaMsg.c_str()) + "}");
  if (ok) { delay(800); ESP.restart(); }
}

// =====================================================================
//  WIFI CÓ INTERNET + CẬP NHẬT TỪ INTERNET
//  Tool vẫn phát WiFi "Modbus-Tool" như cũ, đồng thời vào thêm 1 WiFi có Internet (văn phòng / điện thoại phát).
//  Chỗ chứa bản mới (vd GitHub): <địa chỉ>/version.txt (1 dòng, vd 2026.12.05a) và <địa chỉ>/firmware.bin
// =====================================================================
struct { String ssid, pass, url; } net;
String netMsg; volatile uint8_t netUpd = 0; volatile int netPct = -1;   // netUpd: 0 rỗi, 1 chờ chạy, 2 đang tải, 3 xong/lỗi
void netLoad() {
  net.ssid = net.pass = net.url = "";
  if (!fsOk) return;
  File f = LittleFS.open("/net.txt", "r"); if (!f) return;
  net.ssid = f.readStringUntil('\n'); net.pass = f.readStringUntil('\n'); net.url = f.readStringUntil('\n'); f.close();
  net.ssid.trim(); net.pass.trim(); net.url.trim();
}
void netSave() { if (!fsOk) return; File f = LittleFS.open("/net.txt", "w"); if (!f) return; f.print(net.ssid + "\n" + net.pass + "\n" + net.url + "\n"); f.close(); }
void netConnect() {
  if (!net.ssid.length()) { WiFi.disconnect(); WiFi.mode(WIFI_AP); WiFi.softAP(AP_SSID, AP_PASS); return; }
  WiFi.mode(WIFI_AP_STA); WiFi.softAP(AP_SSID, AP_PASS);
  WiFi.begin(net.ssid.c_str(), net.pass.c_str());
  LOG.println("WiFi Internet: dang vao '" + net.ssid + "'");
}
String netGet(const String& u, int& code) {
  String r; code = -1;
  HTTPClient h; h.setTimeout(10000); h.setFollowRedirects(HTTPC_STRICT_FOLLOW_REDIRECTS);
  if (u.startsWith("https")) { WiFiClientSecure c; c.setInsecure(); if (h.begin(c, u)) { code = h.GET(); if (code == 200) r = h.getString(); h.end(); } }
  else { WiFiClient c; if (h.begin(c, u)) { code = h.GET(); if (code == 200) r = h.getString(); h.end(); } }
  r.trim(); return r;
}
void netDoUpdate() {
  netUpd = 2; netPct = 0; snOn = false; devMode = 'n'; sc.on = false; job.on = false;
  String u = net.url + "/firmware.bin";
  LOG.println("Cap nhat Internet: " + u);
  httpUpdate.rebootOnUpdate(false);
  httpUpdate.onProgress([](int a, int b) { netPct = b > 0 ? (int)((long)a * 100 / b) : 0; });
  t_httpUpdate_return r;
  if (u.startsWith("https")) { WiFiClientSecure c; c.setInsecure(); r = httpUpdate.update(c, u); }
  else { WiFiClient c; r = httpUpdate.update(c, u); }
  if (r == HTTP_UPDATE_OK) { netMsg = "Cap nhat xong, dang khoi dong lai..."; netUpd = 3; netPct = 100; LOG.println(netMsg); delay(1500); ESP.restart(); }
  else { netMsg = "Loi tai / ghi: " + httpUpdate.getLastErrorString(); netUpd = 3; LOG.println(netMsg); }
}
void handleNetScan() {
  if (WiFi.getMode() == WIFI_AP) WiFi.mode(WIFI_AP_STA);       // cần bật STA mới dò được
  int n = WiFi.scanNetworks();
  if (n < 0) { sendJson("{\"ok\":false}"); return; }
  String j = "{\"ok\":true,\"l\":["; String seen = "\n"; uint8_t k = 0;
  for (int pass = 0; pass < n && k < 15; pass++) {            // lấy mạnh nhất trước, bỏ trùng tên
    int best = -1;
    for (int i = 0; i < n; i++) { String s = WiFi.SSID(i); if (!s.length() || seen.indexOf("\n" + s + "\n") >= 0) continue; if (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best)) best = i; }
    if (best < 0) break;
    String s = WiFi.SSID(best); seen += s + "\n";
    bool open = WiFi.encryptionType(best) == WIFI_AUTH_OPEN;
    if (k++) j += ",";
    j += "{\"s\":" + jstr(s.c_str()) + ",\"r\":" + String(WiFi.RSSI(best)) + ",\"o\":" + String(open ? 1 : 0) + "}";
  }
  WiFi.scanDelete();
  if (!net.ssid.length()) WiFi.mode(WIFI_AP);                  // chưa cài WiFi Internet: trả về chỉ phát
  sendJson(j + "]}");
}
void handleNet() {
  bool st = WiFi.status() == WL_CONNECTED;
  String j = "{\"ver\":" + jstr(FW_VER) + ",\"ssid\":" + jstr(net.ssid.c_str()) + ",\"url\":" + jstr(net.url.c_str()) +
             ",\"st\":" + String(st ? "true" : "false") + ",\"ip\":" + jstr(st ? WiFi.localIP().toString().c_str() : "") +
             ",\"rssi\":" + String(st ? WiFi.RSSI() : 0) + ",\"upd\":" + String(netUpd) + ",\"pct\":" + String(netPct) + ",\"msg\":" + jstr(netMsg.c_str()) + "}";
  sendJson(j);
}
void handleNetSave() {
  net.ssid = server.arg("ssid"); net.ssid.trim();
  if (server.hasArg("pass") && server.arg("pass").length()) net.pass = server.arg("pass");   // để trống = giữ mật khẩu cũ
  if (server.arg("clr") == "1") net.pass = "";
  net.url = server.arg("url"); net.url.trim(); while (net.url.endsWith("/")) net.url.remove(net.url.length() - 1);
  netSave(); sendJson("{\"ok\":true}"); delay(200); netConnect();
}
void handleNetCheck() {
  if (WiFi.status() != WL_CONNECTED) { sendJson("{\"ok\":false,\"msg\":\"Chua vao duoc WiFi Internet\"}"); return; }
  if (!net.url.length()) { sendJson("{\"ok\":false,\"msg\":\"Chua nhap dia chi cho chua ban moi\"}"); return; }
  int code; String v = netGet(net.url + "/version.txt", code);
  int nl = v.indexOf('\n'); if (nl > 0) v = v.substring(0, nl); v.trim();
  if (code != 200) { sendJson("{\"ok\":false,\"msg\":" + jstr(("Khong doc duoc version.txt (ma " + String(code) + ")").c_str()) + "}"); return; }
  bool newer = v.length() && strcmp(v.c_str(), FW_VER) > 0;
  sendJson("{\"ok\":true,\"remote\":" + jstr(v.c_str()) + ",\"cur\":" + jstr(FW_VER) + ",\"newer\":" + String(newer ? "true" : "false") + "}");
}
void handleNetUpdate() {
  if (WiFi.status() != WL_CONNECTED || !net.url.length()) { sendJson("{\"ok\":false,\"msg\":\"Chua co WiFi Internet / dia chi\"}"); return; }
  if (netUpd == 1 || netUpd == 2) { sendJson("{\"ok\":true}"); return; }
  netMsg = "Dang tai..."; netPct = 0; netUpd = 1; sendJson("{\"ok\":true}");
}
#define TC_LOCK BusLock L(2000); if (!L.ok) { sendBusy(); return; }
#define TC_IDLE() vTaskDelay(1)
// =====================================================================
//  ĐỒNG HỒ NHIỆT RKC (CB100/CB400/CB500/CB700/CB900)
//  Đối chiếu: RKC IMCB03-E5 (giao thức RKC - ANSI X3.28) và IMCB14-E1 (bản Z-1021 Modbus RTU)
//  Cài trên đồng hồ: giữ SET + bấm <R/S -> Add (địa chỉ, mặc định 0), bPS (2 = 9600),
//                    bIT (0 = 8N1), InT. Đổi xong TẮT / BẬT nguồn mới có tác dụng.
//  Dây: 13 SG, 14 T/R(A), 15 T/R(B)  (CB900)
//  RKC đọc : EOT + địa chỉ 2 số + mã 2 ký tự + ENQ  -> STX + mã + 6 ký tự số + ETX + BCC
//  RKC ghi : EOT + địa chỉ + STX + mã + số + ETX + BCC -> ACK (06) / NAK (15)
//  BCC = XOR các byte sau STX tới hết ETX
//  Modbus (Z-1021): FC03 / FC06, thanh ghi 00H..19H, số nguyên (bỏ dấu chấm theo dải đo)
// =====================================================================
int8_t tcParIdx(const String& id) { for (uint8_t i = 0; i < TC_NPAR; i++) if (id == TC_PARS[i].id) return i; return -1; }

void tcApply() {                         // tách danh sách địa chỉ / tên
  tcN = 0; String s = tcc.ids + ","; String nm = tcc.names + ","; int p = 0, q = 0;
  while (tcN < TC_MAX) {
    int c = s.indexOf(',', p); if (c < 0) break;
    String t = s.substring(p, c); t.trim(); p = c + 1;
    int c2 = nm.indexOf(',', q); String n = c2 < 0 ? "" : nm.substring(q, c2); if (c2 >= 0) q = c2 + 1; n.trim();
    if (!t.length()) continue;
    TcDev d; d.id = constrain(t.toInt(), 0, 99); d.name = n.length() ? n : ("Dong ho " + String(d.id));
    d.proto = tcc.proto; d.dd = tcc.dec; tcd[tcN++] = d;
  }
}
void tcLoad() {
  if (fsOk && LittleFS.exists("/tc.txt")) {
    File f = LittleFS.open("/tc.txt", "r");
    if (f) {
      String l[6]; for (uint8_t i = 0; i < 6; i++) { l[i] = f.readStringUntil('\n'); l[i].trim(); } f.close();
      tcc.proto = l[0].toInt() % 3; tcc.baud = l[1].toInt() ? l[1].toInt() : 9600; tcc.fr = l[2].toInt() % 6;
      tcc.dec = l[3].toInt() % 3; tcc.ids = l[4].length() ? l[4] : "0"; tcc.names = l[5];
    }
  }
  tcApply();
}
void tcSave() {
  if (!fsOk) return; File f = LittleFS.open("/tc.txt", "w"); if (!f) return;
  f.print(String(tcc.proto) + "\n" + tcc.baud + "\n" + tcc.fr + "\n" + tcc.dec + "\n" + tcc.ids + "\n" + tcc.names + "\n"); f.close();
}

// ---------- RKC (ANSI X3.28) ----------
String tcHexLast;                          // khung cuối (hiển thị kiểm tra)
String tcHex(const uint8_t* d, uint8_t n) { String h; char b[4]; for (uint8_t i = 0; i < n; i++) { sprintf(b, "%02X ", d[i]); h += b; } h.trim(); return h; }
// 0 = đọc được, 1 = đồng hồ trả EOT (không có mã này), 2 = không trả lời / sai BCC
uint8_t rkcPoll(uint8_t adr, const char* idn, String& data) {
  openPort(tcc.baud, tcc.fr, 1);
  uint8_t f[6] = { 0x04, (uint8_t)('0' + adr / 10), (uint8_t)('0' + adr % 10), (uint8_t)idn[0], (uint8_t)idn[1], 0x05 };
  while (rs485.available()) rs485.read();
  rs485.write(f, 6);
  uint8_t r[24]; uint8_t n = 0; uint32_t t0 = millis(); bool done = false;
  while (millis() - t0 < 350 && !done) {
    while (rs485.available() && n < sizeof(r)) {
      r[n++] = rs485.read();
      if (n == 1 && r[0] == 0x04) { done = true; break; }                   // EOT: không có mã này
      if (n >= 2 && r[n - 2] == 0x03) { done = true; break; }               // ETX + BCC
    }
    TC_IDLE();
  }
  uint8_t eot = 0x04; rs485.write(&eot, 1);                                  // kết thúc phiên
  tcHexLast = "TX " + tcHex(f, 6) + " / RX " + (n ? tcHex(r, n) : String("(khong co)"));
  if (n == 1 && r[0] == 0x04) return 1;
  if (n < 6 || r[0] != 0x02 || r[1] != (uint8_t)idn[0] || r[2] != (uint8_t)idn[1] || r[n - 2] != 0x03) return 2;
  uint8_t bcc = 0; for (uint8_t i = 1; i < n - 1; i++) bcc ^= r[i];
  if (bcc != r[n - 1]) return 2;
  data = ""; for (uint8_t i = 3; i < n - 2; i++) data += (char)r[i];
  data.trim(); return 0;
}
// 0 = ACK, 1 = NAK (sai dải / không cho ghi), 2 = không trả lời
uint8_t rkcSel(uint8_t adr, const char* idn, const String& val) {
  openPort(tcc.baud, tcc.fr, 1);
  uint8_t f[24]; uint8_t n = 0;
  f[n++] = 0x04; f[n++] = '0' + adr / 10; f[n++] = '0' + adr % 10; f[n++] = 0x02;
  f[n++] = idn[0]; f[n++] = idn[1];
  for (uint8_t i = 0; i < val.length() && i < 6; i++) f[n++] = val[i];
  f[n++] = 0x03;
  uint8_t bcc = 0; for (uint8_t i = 4; i < n; i++) bcc ^= f[i]; f[n++] = bcc;
  while (rs485.available()) rs485.read();
  rs485.write(f, n);
  uint8_t a = 0; uint32_t t0 = millis();
  while (millis() - t0 < 400) { if (rs485.available()) { a = rs485.read(); if (a == 0x06 || a == 0x15) break; } TC_IDLE(); }
  uint8_t eot = 0x04; rs485.write(&eot, 1);
  tcHexLast = "TX " + tcHex(f, n) + " / RX " + (a ? tcHex(&a, 1) : String("(khong co)"));
  return a == 0x06 ? 0 : (a == 0x15 ? 1 : 2);
}
uint8_t decOf(const String& s) { int p = s.indexOf('.'); return p < 0 ? 0 : s.length() - p - 1; }

// ---------- Modbus (Z-1021) ----------
float tcScale(int16_t raw, uint8_t kind, uint8_t dd) { float d = kind == 0 ? pow(10, dd) : (kind == 1 ? 10 : 1); return raw / d; }
uint8_t tcMbRead(uint8_t id, uint8_t reg, uint8_t cnt) { openPort(tcc.baud, tcc.fr, id); return node.readHoldingRegisters(reg, cnt); }

// Đọc 1 thông số theo mã (dùng cho bảng thông số). Trả về 0 ok
uint8_t tcRead(TcDev& d, uint8_t pi, float& v, String& txt) {
  const TcPar& p = TC_PARS[pi];
  if (d.proto == 1) {
    String s; uint8_t r = rkcPoll(d.id, p.id, s); if (r) return r;
    v = s.toFloat(); txt = s; if (pi == 0) d.dd = decOf(s); return 0;
  }
  if (p.reg == 0xFF) return 1;
  uint8_t r = tcMbRead(d.id, p.reg, 1); countRc(r); if (r) return r < 0x10 ? 1 : 2;
  v = tcScale((int16_t)node.getResponseBuffer(0), p.kind, d.dd);
  txt = String(v, p.kind == 0 ? d.dd : (p.kind == 1 ? 1 : 0)); return 0;
}
uint8_t tcWrite(TcDev& d, uint8_t pi, float v) {
  const TcPar& p = TC_PARS[pi];
  if (p.ro) return 3;
  uint8_t dp = p.kind == 0 ? d.dd : (p.kind == 1 ? 1 : 0);
  if (d.proto == 1) {
    String s = String(v, (unsigned int)dp); if (s.length() > 6) return 4;
    return rkcSel(d.id, p.id, s);
  }
  if (p.reg == 0xFF) return 1;
  int32_t raw = lround(v * pow(10, dp)); if (raw < -32768 || raw > 32767) return 4;
  openPort(tcc.baud, tcc.fr, d.id);
  uint8_t r = node.writeSingleRegister(p.reg, (uint16_t)(int16_t)raw); countRc(r);
  return r == 0 ? 0 : (r < 0x10 ? 1 : 2);
}
String tcRcText(uint8_t r) {
  switch (r) { case 0: return "OK"; case 1: return "Dong ho tu choi (khong co thong so nay / sai dai / dang khoa)";
    case 2: return "Khong tra loi"; case 3: return "Thong so chi doc"; case 4: return "So qua dai / qua lon"; }
  return "Loi " + String(r);
}

// Nhận giao thức: thử Modbus (nếu khung 8 bit và địa chỉ >= 1) rồi RKC
uint8_t tcDetect(uint8_t id) {
  if ((tcc.proto == 0 || tcc.proto == 2) && tcc.fr < 4 && id >= 1) {
    openPort(tcc.baud, tcc.fr, id);
    if (rawRead(id, 0x00, 1, tcc.baud, nullptr, nullptr, nullptr) <= 1) return 2;   // trả lời (kể cả báo lỗi) = có Modbus
  }
  if (tcc.proto == 0 || tcc.proto == 1) { String s; if (rkcPoll(id, "M1", s) == 0) return 1; }
  return 0;
}

void tcPollOne(TcDev& d) {
  if (d.proto == 0) { d.proto = tcDetect(d.id); if (!d.proto) { d.ok = false; if (d.fails < 250) d.fails++; return; } }
  bool slow = (d.slow++ % 5) == 0;
  if (d.proto == 2) {
    uint8_t r = tcMbRead(d.id, 0x00, 9); countRc(r);
    if (r) { d.ok = false; if (d.fails < 250) d.fails++; if (d.fails >= 3 && tcc.proto == 0) d.proto = 0; return; }
    d.ok = true; d.fails = 0;
    d.pv = tcScale((int16_t)node.getResponseBuffer(0), 0, d.dd); d.al1 = node.getResponseBuffer(3); d.al2 = node.getResponseBuffer(4);
    d.bo = node.getResponseBuffer(5); d.sv = tcScale((int16_t)node.getResponseBuffer(6), 0, d.dd);
    d.a1 = tcScale((int16_t)node.getResponseBuffer(7), 0, d.dd); d.a2 = tcScale((int16_t)node.getResponseBuffer(8), 0, d.dd);
    if (tcMbRead(d.id, 0x19, 1) == 0) d.sr = node.getResponseBuffer(0);
    if (slow && tcMbRead(d.id, 0x0D, 1) == 0) d.at = node.getResponseBuffer(0);
    return;
  }
  String s; uint8_t r = rkcPoll(d.id, "M1", s);
  if (r) { d.ok = false; if (d.fails < 250) d.fails++; if (d.fails >= 3 && tcc.proto == 0) d.proto = 0; return; }
  d.ok = true; d.fails = 0; d.pv = s.toFloat(); d.dd = decOf(s);
  if (rkcPoll(d.id, "S1", s) == 0) d.sv = s.toFloat();
  if (rkcPoll(d.id, "AA", s) == 0) d.al1 = s.toInt(); else d.al1 = -1;
  if (rkcPoll(d.id, "AB", s) == 0) d.al2 = s.toInt(); else d.al2 = -1;
  if (rkcPoll(d.id, "B1", s) == 0) d.bo = s.toInt();
  if (rkcPoll(d.id, "SR", s) == 0) d.sr = s.toInt();
  if (slow) {
    if (rkcPoll(d.id, "G1", s) == 0) d.at = s.toInt();
    if (rkcPoll(d.id, "ER", s) == 0) d.er = s.toInt();
    if (rkcPoll(d.id, "A1", s) == 0) d.a1 = s.toFloat();
    if (rkcPoll(d.id, "A2", s) == 0) d.a2 = s.toFloat();
  }
}
void tcPoll() { for (uint8_t i = 0; i < tcN; i++) { tcPollOne(tcd[i]); TC_IDLE(); } }

void tcScanStep() {                       // mỗi lần 1 địa chỉ, thử Modbus + RKC
  if (!tcs.on) return;
  uint8_t a = tcs.cur;
  uint8_t p = tcDetect(a);
  if (p) {
    String s; float pv = NAN;
    if (p == 1 && rkcPoll(a, "M1", s) == 0) pv = s.toFloat();
    if (p == 2 && tcMbRead(a, 0, 1) == 0) pv = (int16_t)node.getResponseBuffer(0);
    if (tcs.found.length()) tcs.found += ",";
    tcs.found += "{\"id\":" + String(a) + ",\"p\":" + String(p) + ",\"pv\":" + (p == 1 ? jstr(s.c_str()) : num(pv, 0)) + "}";
  }
  if (tcs.cur >= tcs.to) { tcs.on = false; tcMsg = "Do xong"; } else tcs.cur++;
}

String tcDevJson(const TcDev& d) {
  uint8_t dp = d.dd;
  String j = "{\"id\":" + String(d.id) + ",\"name\":" + jstr(d.name.c_str()) + ",\"p\":" + String(d.proto) + ",\"ok\":" + (d.ok ? "true" : "false");
  j += ",\"dd\":" + String(dp) + ",\"pv\":" + num(d.pv, dp) + ",\"sv\":" + num(d.sv, dp) + ",\"a1\":" + num(d.a1, dp) + ",\"a2\":" + num(d.a2, dp);
  j += ",\"al1\":" + String(d.al1) + ",\"al2\":" + String(d.al2) + ",\"bo\":" + String(d.bo) + ",\"sr\":" + String(d.sr) + ",\"at\":" + String(d.at) + ",\"er\":" + String(d.er) + "}";
  return j;
}
void handleTc() {
  String j = "{\"cfg\":{\"p\":" + String(tcc.proto) + ",\"b\":" + String(tcc.baud) + ",\"f\":" + String(tcc.fr) + ",\"d\":" + String(tcc.dec);
  j += ",\"ids\":" + jstr(tcc.ids.c_str()) + ",\"nm\":" + jstr(tcc.names.c_str()) + "},\"msg\":" + jstr(tcMsg.c_str()) + ",\"raw\":" + jstr(tcHexLast.c_str());
  j += ",\"scan\":{\"on\":" + String(tcs.on ? "true" : "false") + ",\"cur\":" + String(tcs.cur) + ",\"to\":" + String(tcs.to) + ",\"found\":[" + tcs.found + "]},\"d\":[";
  for (uint8_t i = 0; i < tcN; i++) { if (i) j += ","; j += tcDevJson(tcd[i]); }
  sendJson(j + "]}");
}
void handleTcSave() { TC_LOCK
  tcc.proto = server.arg("p").toInt() % 3; tcc.baud = server.arg("b").toInt() ? server.arg("b").toInt() : 9600;
  tcc.fr = server.arg("f").toInt() % 6; tcc.dec = server.arg("d").toInt() % 3;
  tcc.ids = server.arg("ids"); tcc.names = server.arg("nm"); tcc.ids.replace(" ", "");
  if (!tcc.ids.length()) tcc.ids = "0";
  tcSave(); tcApply(); tcs.on = false; lastPoll = 0; tcMsg = "Da luu";
  sendJson("{\"ok\":true}");
}
void handleTcRd() { TC_LOCK
  uint8_t i = server.arg("i").toInt(); if (i >= tcN) { sendJson("{\"ok\":false}"); return; }
  TcDev& d = tcd[i]; if (!d.proto) d.proto = tcDetect(d.id);
  String k = server.arg("k"); String j = "{\"ok\":true,\"p\":" + String(d.proto) + ",\"v\":{";
  bool first = true;
  for (uint8_t pi = 0; pi < TC_NPAR; pi++) {
    if (k.length() && k != TC_PARS[pi].id) continue;
    float v; String t; uint8_t r = d.proto ? tcRead(d, pi, v, t) : 2;
    if (!first) j += ","; first = false;
    j += "\"" + String(TC_PARS[pi].id) + "\":" + (r == 0 ? jstr(t.c_str()) : String("null"));
    TC_IDLE();
  }
  sendJson(j + "}}");
}
void handleTcWr() { TC_LOCK
  uint8_t i = server.arg("i").toInt(); if (i >= tcN) { sendJson("{\"ok\":false,\"msg\":\"sai so thu tu\"}"); return; }
  TcDev& d = tcd[i]; if (!d.proto) d.proto = tcDetect(d.id);
  int8_t pi = tcParIdx(server.arg("k")); if (pi < 0) { sendJson("{\"ok\":false,\"msg\":\"sai ma\"}"); return; }
  float v = server.arg("v").toFloat();
  uint8_t r = d.proto ? tcWrite(d, pi, v) : 2;
  String t; float rb = NAN; if (r == 0) { delay(30); tcRead(d, pi, rb, t); }
  tcMsg = String(TC_PARS[pi].id) + " = " + server.arg("v") + ": " + tcRcText(r); if (r == 0) tcMsg += " (doc lai " + t + ")";
  LOG.println(tcMsg);
  sendJson("{\"ok\":" + String(r == 0 ? "true" : "false") + ",\"msg\":" + jstr(tcMsg.c_str()) + ",\"rb\":" + jstr(t.c_str()) + "}");
}
void tcStopScan() { tcs.on = false; }
void handleTcScan() { TC_LOCK
  tcs.from = constrain(server.arg("a").toInt(), 0, 99); tcs.to = constrain(server.arg("z").toInt(), tcs.from, 99);
  tcs.cur = tcs.from; tcs.found = ""; tcs.on = server.arg("stop").length() == 0; tcMsg = tcs.on ? "Dang do..." : "Da dung";
  sendJson("{\"ok\":true}");
}

void mbWork() {
  handleSerial();
  if (netUpd == 1) { netDoUpdate(); return; }   // cập nhật từ Internet (chạy ở nhân 0, web vẫn trả lời tiến độ)
  if (snOn) { sniffStep(); return; }           // đang nghe đường 485: không gửi gì
  if (job.on) { jobStep(); return; }
  if (sc.on) {
    scanStep();
    if (!sc.on) LOG.printf("Do xong: tim thay %u thiet bi\n", sc.nFound);
    return;
  }
  if (tcs.on && devMode == 't') { tcScanStep(); return; }   // dò đồng hồ nhiệt
  if (autoPrint && millis() - lastAuto >= 1000) { lastAuto = millis(); printInv(); }
  uint32_t period = (devMode == 'p') ? 2000 : (devMode == 'd' ? 500 : (devMode == 't' ? 800 : 1000));
  if (devMode == 'i' && invFails >= 3) period = 3000;     // không trả lời: thưa lại
  if (devMode != 'n' && millis() - lastPoll >= period) {
    lastPoll = millis();
    if (devMode == 'i') pollInv();
    else if (devMode == 'd') pollDual();
    else if (devMode == 'p') pollPm();
    else if (devMode == 't') tcPoll();
  }
}
void mbTask(void* arg) {
  for (;;) {
    { BusLock L(5000); if (L.ok) mbWork(); }
    vTaskDelay(2);
  }
}

void setup() {
  LOG.begin(115200);
  delay(200);
  busMtx = xSemaphoreCreateRecursiveMutex();
  LOG.println(); LOG.println();
  LOG.println(String("=== Modbus Tool ESP32-S3 - ban ") + FW_VER + " - khoi dong ===");
  loadCfg();
  useInv();
  fsOk = LittleFS.begin(true);   // true: tự định dạng lần đầu
  if (fsOk) LittleFS.mkdir("/bk");
  LOG.println(fsOk ? F("LittleFS: OK") : F("LittleFS: LOI - Tools > Partition Scheme chon loai co SPIFFS/LittleFS"));

  netLoad();
  tcLoad();
  WiFi.persistent(false);
  WiFi.mode(net.ssid.length() ? WIFI_AP_STA : WIFI_AP);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS);
  if (net.ssid.length()) WiFi.begin(net.ssid.c_str(), net.pass.c_str());
  LOG.println(apOk ? F("softAP: OK") : F("softAP: LOI"));
  LOG.print("WiFi '"); LOG.print(AP_SSID); LOG.print("' / '"); LOG.print(AP_PASS);
  LOG.print("'. Mo trinh duyet: http://"); LOG.println(WiFi.softAPIP());

  server.on("/", []() { server.sendHeader("Cache-Control","no-store"); server.send_P(200, "text/html; charset=utf-8", PAGE); });
  server.on("/api/cfg", handleCfg);
  server.on("/api/savecfg", handleSaveCfg);
  server.on("/api/dev/save", handleDevSave);
  server.on("/api/dev/load", handleDevLoad);
  server.on("/api/dev/del", handleDevDel);
  server.on("/api/mode", handleMode);
  server.on("/api/sniff/start", handleSniffStart);
  server.on("/api/sniff/stop", handleSniffStop);
  server.on("/api/sniff/status", handleSniffStatus);
  server.on("/api/sniff/csv", handleSniffCsv);
  server.on("/api/ota", HTTP_POST, handleOtaDone, handleOtaUpload);
  server.on("/api/net", handleNet);
  server.on("/api/net/save", handleNetSave);
  server.on("/api/net/scan", handleNetScan);
  server.on("/api/net/check", handleNetCheck);
  server.on("/api/net/update", handleNetUpdate);
  server.on("/api/inv", handleInv);
  server.on("/api/dual", handleDual);
  server.on("/api/pm", handlePm);
  server.on("/api/tc", handleTc);
  server.on("/api/tc/save", handleTcSave);
  server.on("/api/tc/rd", handleTcRd);
  server.on("/api/tc/wr", handleTcWr);
  server.on("/api/tc/scan", handleTcScan);
  server.on("/api/cmd", handleCmd);
  server.on("/api/freq", handleFreq);
  server.on("/api/rd", handleRd);
  server.on("/api/wr", handleWr);
  server.on("/api/scan/start", handleScanStart);
  server.on("/api/scan/stop", handleScanStop);
  server.on("/api/scan/status", handleScanStatus);
  server.on("/api/rawtest", handleRawTest);
  server.on("/api/fc", handleFc);
  server.on("/api/pkreset", []() { pktOk = pktCrc = pktTmo = pktOther = 0; sendJson("{\"ok\":true}"); });
  server.on("/api/diag", handleDiag);
  server.on("/api/bk/start", handleBkStart);
  server.on("/api/bk/status", handleBkStatus);
  server.on("/api/bk/stop", []() { job.on = false; job.msg = "Da dung"; sendJson("{\"ok\":true}"); });
  server.on("/api/bk/list", handleBkList);
  server.on("/api/bk/dl", handleBkDl);
  server.on("/api/bk/del", handleBkDel);
  server.on("/api/bk/upload", HTTP_POST, []() { sendJson("{\"ok\":true}"); }, handleUploadData);
  server.onNotFound([]() { server.sendHeader("Location", "/", true); server.send(302, "text/plain", ""); });
  server.begin();
  xTaskCreatePinnedToCore(mbTask, "modbus", 8192, NULL, 1, NULL, 0);   // đọc Modbus chạy riêng nhân 0
  LOG.println(F("Go 'help' de xem lenh Serial."));
  printCfg();
}

// Nhân 1: chỉ lo web -> luôn mượt
void loop() {
  server.handleClient();
  delay(1);
}
