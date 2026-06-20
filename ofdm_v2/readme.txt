========================================================================
SISO CP-OFDM GERÇEK ZAMANLI ALICI: CONSTELLATION GÖSTERİMİ VE BER-SNR PERFORMANS ANALİZİ
========================================================================

[TR]
AÇIKLAMA:
Bu MATLAB kodu, SDR (Yazılım Tanımlı Radyo -  USRP B200) üzerinden gerçek zamanlı sinyal okuyan ve CP-OFDM tabanlı bir haberleşme sisteminin başarımını (performansını) analiz eden kapsamlı bir simülasyon betiğidir. Kod, donanımdan alınan gerçek veriler ile algoritmik gürültü (AWGN) modellerini birleştirerek sistemin Bit Hata Oranını (BER) hesaplar.

TEMEL İŞLEMLER VE ALGORİTMALAR:
1. Donanım Senkronizasyonu: Gelen SDR sinyalinin başlangıç noktası (preamble) tespit edilir ve Taşıyıcı Frekans Kayması (CFO) düzeltilir.
2. Kanal Kestirimi ve Faz İzleme: Eşitleme (Equalization) işlemi yapılır ve kalan faz hatalarını gidermek için Karar Yönelimli Faz İzleme (Decision-Directed Phase Tracking) algoritması uygulanır.
3. AWGN Döngüsü: Sinyal üzerine 0 dB ile 40 dB arasında değişen seviyelerde sentetik gürültü (AWGN) eklenerek sistemin gürültülü ortamlardaki teorik dayanıklılığı test edilir.
4. Otomatik Veri Kaydı: Her simülasyon sonucunda verilerin birbirine karışmaması için o ana ait tarih ve saat damgasıyla özel bir klasör oluşturulur.

ÇIKTILAR (OFDM_Sonuclar_YIL_AY_GUN_SAAT Klasörü):
- OFDM_BER_Grafik.png  : Constellation (Takımyıldızı) ve BER-SNR eğrisinin kayıpsız ekran görüntüsü.
- OFDM_BER_Grafik.fig  : İleride MATLAB üzerinden tekrar açıp düzenlenebilecek figür dosyası.
- OFDM_BER_Verileri.mat: Çizdirilen grafiklere ait SNR, BER ve IQ noktalarının ham verileri.
- OFDM_BER_Verileri.txt: Simülasyonda iletilen toplam bit sayısını ve her bir SNR değerine karşılık gelen ortalama BER sonuçlarını içeren özet tablo.

KULLANIM:
Script dosyasını MATLAB üzerinde doğrudan çalıştırın. Komut penceresindeki (Command Window) yönlendirmeleri ve anlık "Frame" ilerlemelerini takip edebilirsiniz. Hedeflenen çerçeve sayısına (Target_Frames) ulaşıldığında kod tüm analizleri tamamlayıp dosyaları otomatik olarak bulunduğunuz dizine kaydedecektir.

Kaç tane Frame toplamak istiyorsanız kodlarda bulunan "Target_Frames = 400;" değişkenini değiştirebilirsiniz.

----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

========================================================================
SISO CP-OFDM REAL-TIME RECEIVER: CONSTELLATION DISPLAY AND BER-SNR PERFORMANCE ANALYSIS
========================================================================

[ENG]
DESCRIPTION:
This MATLAB code is a comprehensive simulation script that reads real-time signals via SDR (Software Defined Radio - USRP B200) and analyzes the performance of a CP-OFDM-based communication system. The code calculates the Bit Error Rate (BER) of the system by combining real data captured from hardware with algorithmic noise (AWGN) models.

CORE OPERATIONS AND ALGORITHMS:
1. Hardware Synchronization: The preamble of the incoming SDR signal is detected, and the Carrier Frequency Offset (CFO) is corrected.
2. Channel Estimation and Phase Tracking: Equalization is performed, and a Decision-Directed Phase Tracking algorithm is applied to eliminate residual phase errors.
3. AWGN Loop: Synthetic noise (AWGN) ranging from 0 dB to 40 dB is added to the signal to test the system's theoretical resilience in noisy environments.
4. Automated Data Logging: To prevent data overlap, a unique folder is created for each simulation result, labeled with a timestamp (date and hour).

OUTPUTS (OFDM_Sonuclar_YEAR_MONTH_DAY_HOUR Folder):

- OFDM_BER_Grafik.png: A high-resolution screenshot of the Constellation diagram and the BER-SNR curve.
- OFDM_BER_Grafik.fig: A MATLAB figure file that can be reopened and edited later.
- OFDM_BER_Verileri.mat: Raw data containing SNR, BER, and IQ points used for the generated plots.
- OFDM_BER_Verileri.txt: A summary table including the total number of transmitted bits and the average BER results corresponding to each SNR value.

USAGE:
Run the script directly in MATLAB. You can follow the prompts and real-time "Frame" progress in the Command Window. Once the Target_Frames count is reached, the code will complete all analyses and automatically save the files to your current directory.

You can modify the "Target_Frames = 400;" variable in the code to specify the number of frames you wish to collect.