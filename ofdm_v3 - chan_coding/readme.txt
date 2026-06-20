======================================================================
SISO CP-OFDM: METİN AKTARIMI VE EŞZAMANLI PERFORMANS ANALİZİ (CONSTELLATION & BER-SNR)
======================================================================

[TR]
AÇIKLAMA:
Bu proje, Yazılım Tanımlı Radyo (SDR - USRP B200) donanımları üzerinden gerçek zamanlı çalışan Tek Giriş Tek Çıkışlı (SISO) CP-OFDM tabanlı bir haberleşme sisteminin tam MATLAB uygulamasını içermektedir. Kodlar, metin verilerinin (ör. "HELLO OFDM") sürekli iletimini ve alımını sağlarken saf donanım performansını test etmek üzere tasarlanmıştır. Çift hatlı (twin-pipeline) alıcı mimarisi sayesinde, hem gerçek donanım verileri üzerinden hem de sentetik AWGN taramaları (0 dB - 40 dB) yapılarak sistemin Bit Hata Oranı (BER) hesaplanmaktadır.

TEMEL İŞLEMLER VE ALGORİTMALAR:
1. Sürekli İletim: Verici betiği, USRP donanımını doyuma sokmamak adına enerji korunum mekanizmalarıyla sürekli bir döngüde çalışır.
2. Donanım Senkronizasyonu: Gelen SDR sinyalinin başlangıç noktası (preamble) Zadoff-Chu dizisi ile tespit edilir ve Taşıyıcı Frekans Kayması (CFO) düzeltilir.
3. Kanal Kestirimi ve Faz İzleme: Özel bir pilot sembolü (8. OFDM sembolünün tamamı) kullanılarak kanal kestirimi yapılır. Kalan faz hatalarını gidermek için Karar Yönelimli Faz İzleme (Decision-Directed Phase Tracking) algoritması uygulanır.
4. AWGN Döngüsü ve Analiz: Donanımdan alınan veriler için BER hesaplanırken, eşzamanlı olarak sinyal üzerine sentetik gürültü eklenerek sistemin teorik dayanıklılığı test edilir.
5. Otomatik Veri Kaydı: Her simülasyon sonucunda verilerin birbirine karışmaması için o ana ait tarih ve saat damgasıyla özel bir klasör oluşturulur.


DOSYA YAPISI:
- ofdm_tx.m: Ana verici betiği. OFDM ızgarasını oluşturur ve SDR üzerinden sürekli iletim sağlar.
- ofdm_rx.m: Ana alıcı betiği. Çerçeveleri dinler, senkronize olur, demodülasyon yapar ve BER analizlerini gerçekleştirir.
- OFDM_define_params.m: Tüm sistem, modülasyon ve donanım parametrelerini içeren merkezi yapılandırma dosyası.
- OFDM_generate_data_bits.m: İletilecek metin mesajını içeren bit dizisini üretir.
- OFDM_modulation.m: Zaman domeni sinyalini oluşturmak için IFFT uygular ve döngüsel öneki (CP) ekler.
- OFDM_demodulation.m: Döngüsel öneki (CP) kaldırır ve frekans domeni ızgarasını elde etmek için FFT uygular.

Target_Frames değerine ulaşıldığında kod tüm analizleri tamamlayıp dosyaları otomatik olarak kaydedecektir. Kaç tane Frame toplamak istiyorsanız alıcı kodunda bulunan "Target_Frames = 1000;" değişkenini değiştirebilirsiniz.

------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

======================================================================
SISO CP-OFDM: TEXT TRANSMISSION AND SIMULTANEOUS PERFORMANCE ANALYSIS (CONSTELLATION & BER-SNR)
======================================================================


[EN]
DESCRIPTION:
This project includes the complete MATLAB implementation of a real-time Single-Input Single-Output (SISO) CP-OFDM based communication system operating over Software Defined Radio (SDR - USRP B200) hardware. The code is designed to test pure hardware performance by enabling continuous transmission and reception of text data (e.g., "HELLO OFDM"). Featuring a twin-pipeline receiver architecture, the system calculates the Bit Error Rate (BER) using both real-time hardware data and synthetic algorithmic noise (AWGN) models.

CORE OPERATIONS AND ALGORITHMS:
1. Continuous Transmission: The transmitter script operates in a continuous loop with energy conservation mechanisms to prevent USRP hardware saturation.
2. Hardware Synchronization: The preamble of the incoming SDR signal is detected using Zadoff-Chu sequences, and the Carrier Frequency Offset (CFO) is corrected.
3. Channel Estimation and Phase Tracking: Equalization is performed using a dedicated pilot symbol (the entire 8th OFDM symbol), and a Decision-Directed Phase Tracking algorithm is applied to eliminate residual phase errors.
4. AWGN Loop and Analysis: While calculating BER for hardware data, the system simultaneously adds synthetic noise (ranging from 0 dB to 40 dB) to test theoretical resilience in noisy environments.
5. Automated Data Logging: To prevent data overlap, a unique folder is created for each simulation result, labeled with a timestamp (date and hour).


FILE STRUCTURE:
- ofdm_tx.m: Main transmitter script. Generates the OFDM grid and provides continuous transmission via SDR.
- ofdm_rx.m: Main receiver script. Listens for frames, synchronizes, demodulates, and performs BER analysis.
- OFDM_define_params.m: Central configuration file containing all system, modulation, and hardware parameters.
- OFDM_generate_data_bits.m: Generates the bitstream containing the text message payload.
- OFDM_modulation.m: Applies IFFT and adds the cyclic prefix (CP) to create the time-domain signal.
- OFDM_demodulation.m: Removes the CP and applies FFT to retrieve the frequency-domain grid.


 Once the "Target_Frames" (default = 1000) count is reached, the code will complete all analyses and save the files automatically.