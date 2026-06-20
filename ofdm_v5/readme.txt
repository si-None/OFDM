=================================================================
SISO CP-OFDM: MULTİMEDYA (METİN VE GÖRÜNTÜ) AKTARIMI VE EŞZAMANLI PERFORMANS ANALİZİ (CONSTELLATION, BER-SNR & IMAGE RECONSTRUCTION)
=================================================================

[TR]
AÇIKLAMA:
Bu proje, Yazılım Tanımlı Radyo (SDR - USRP B200) donanımları üzerinden gerçek zamanlı çalışan Tek Giriş Tek Çıkışlı (SISO) CP-OFDM tabanlı bir haberleşme sisteminin tam MATLAB uygulamasını içermektedir. Yeni sürümle birlikte sistem; metin verilerinin (çoğunluk oylaması/repetition code ile) ve görüntü dosyalarının (frame parçalanması ile) sürekli iletimini ve alımını sağlarken saf donanım performansını test etmek üzere tasarlanmıştır. Çift hatlı (twin-pipeline) alıcı mimarisi sayesinde, hem gerçek donanım verileri üzerinden hata analizi yapılmakta hem de sentetik AWGN taramaları (0 dB - 40 dB) yapılarak sistemin Bit Hata Oranı (BER) hesaplanmaktadır.

TEMEL İŞLEMLER VE ALGORİTMALAR:
1. Sürekli İletim: Verici betiği, USRP donanımını doyuma sokmamak adına enerji korunum mekanizmalarıyla metin ve görüntü (multimedya) çerçevelerini sürekli bir döngüde iletir.
2. Donanım Senkronizasyonu: Gelen SDR sinyalinin başlangıç noktası (preamble) Zadoff-Chu dizisi ile tespit edilir ve Taşıyıcı Frekans Kayması (CFO) düzeltilir.
3. Kanal Kestirimi ve Faz İzleme: Özel bir pilot sembolü kullanılarak kanal kestirimi yapılır. Kalan faz hatalarını gidermek için Karar Yönelimli Faz İzleme (Decision-Directed Phase Tracking) algoritması uygulanır.
4. Multimedya İşleme: Metinler için Tekrarlama Kodu (Repetition Code) ve Çoğunluk Oylaması (Majority Vote) kullanılarak hata dayanıklılığı artırılır. Görüntü verisi özel başlık (header) yapıları ile paketlere ayrılır ve alıcıda yeniden birleştirilir.
5. AWGN Döngüsü ve Analiz: Donanımdan alınan veriler için BER hesaplanırken, eşzamanlı olarak sinyal üzerine sentetik gürültü eklenerek sistemin teorik dayanıklılığı test edilir.
6. Otomatik Veri Kaydı: Hedeflenen frame sayısına ulaşıldığında, sistem otomatik olarak analiz raporu (.txt), çalışma verileri (.mat) ve performans grafiklerini (.png) tarih/saat damgalı bir klasöre kaydeder.

DOSYA YAPISI:
- ofdm_tx.m: Ana verici betiği. Metin ve resim verilerini hazırlar, OFDM ızgarasını oluşturur ve SDR üzerinden sürekli iletim sağlar.
- ofdm_rx.m: Ana alıcı betiği. Çerçeveleri dinler, senkronize olur, demodülasyon yapar, çoğunluk oylaması ile metni ve header indeksleriyle resmi geri çatar, BER analizlerini gerçekleştirir.
- OFDM_define_params.m: Tüm sistem, modülasyon, donanım ve multimedya (Header/Payload) parametrelerini içeren merkezi yapılandırma dosyası.
- OFDM_modulation.m: Zaman domeni sinyalini oluşturmak için IFFT uygular ve döngüsel öneki (CP) ekler.
- OFDM_demodulation.m: Döngüsel öneki (CP) kaldırır ve frekans domeni ızgarasını elde etmek için FFT uygular.

"Target_Frames" değişkeni değiştirilerek BER-SNR eğrisi çizdirmek için alınması gereken toplam Frame sayısı belirtilir. Belirtilen Frame sayısı alındıktan sonra eğer alınması istenen fotoğraf tam olarak decode edilemese bile sistem BER-SNR çizimini tamamlar ancak Frame almaya devam ederek fotoğrafın hatasız bir şekilde decode edilmesini sağlar.

----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

=================================================================
SISO CP-OFDM: MULTIMEDIA (TEXT AND IMAGE) TRANSMISSION AND SIMULTANEOUS PERFORMANCE ANALYSIS (CONSTELLATION, BER-SNR & IMAGE RECONSTRUCTION)
=================================================================

[EN]
DESCRIPTION:
This project contains a full MATLAB implementation of a Single-Input Single-Output (SISO) CP-OFDM based communication system operating in real-time over Software Defined Radio (SDR - USRP B200) hardware. With the new version, the system is designed to test pure hardware performance while providing continuous transmission and reception of text data (via majority voting/repetition code) and image files (via frame segmentation). Thanks to the twin-pipeline receiver architecture, error analysis is performed on real hardware data, and the Bit Error Rate (BER) of the system is calculated by performing synthetic AWGN sweeps (0 dB - 40 dB) simultaneously.

CORE OPERATIONS AND ALGORITHMS:
1. Continuous Transmission: The transmitter script transmits text and image (multimedia) frames in a continuous loop using energy conservation mechanisms to prevent SDR hardware saturation.
2. Hardware Synchronization: The starting point of the incoming SDR signal (preamble) is detected using a Zadoff-Chu sequence, and Carrier Frequency Offset (CFO) is corrected.
3. Channel Estimation and Phase Tracking: Channel estimation is performed using a specific pilot symbol. A Decision-Directed Phase Tracking algorithm is applied to eliminate residual phase errors.
4. Multimedia Processing: Error resilience is increased by using Repetition Code and Majority Voting for texts. Image data is divided into packets with custom header structures and reassembled at the receiver.
5. AWGN Loop and Analysis: While BER is calculated for data received from hardware, synthetic noise is simultaneously added to the signal to test the theoretical robustness of the system.
6. Automatic Data Logging: When the targeted frame count is reached, the system automatically saves the analysis report (.txt), workspace data (.mat), and performance dashboards (.png) to a timestamped folder.

FILE STRUCTURE:
- ofdm_tx.m: Main transmitter script. Prepares text and image data, creates the OFDM grid, and ensures continuous transmission via SDR.
- ofdm_rx.m: Main receiver script. Listens to frames, synchronizes, demodulates, reconstructs text via majority voting and image via header indices, and performs BER analysis.
- OFDM_define_params.m: Central configuration file containing all system, modulation, hardware, and multimedia (Header/Payload) parameters.
- OFDM_modulation.m: Applies IFFT and adds the cyclic prefix (CP) to generate the time-domain signal.
- OFDM_demodulation.m: Removes the cyclic prefix (CP) and applies FFT to obtain the frequency-domain grid.

By modifying the "Target_Frames" variable, you specify the total number of frames required to plot the BER-SNR curve. Once the specified number of frames is received, the system completes the BER-SNR plot even if the target image has not yet been fully decoded. However, it will continue to receive frames to ensure the image is decoded error-free.