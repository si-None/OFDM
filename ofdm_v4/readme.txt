======================================================================
SISO CP-OFDM: GERÇEK ZAMANLI GÖRÜNTÜ İLETİMİ VE PERFORMANS ANALİZİ (CONSTELLATION & BER-SNR)
======================================================================

[TR]
AÇIKLAMA:
Bu proje, Yazılım Tanımlı Radyo (SDR - USRP B200) donanımları üzerinden gerçek zamanlı çalışan Tek Giriş Tek Çıkışlı (SISO) CP-OFDM tabanlı bir haberleşme sisteminin tam MATLAB uygulamasını içermektedir. Sistem, 256x256 çözünürlüğünde RGB (renkli) bir görüntüyü paketlere bölerek SDR üzerinden kablosuz olarak iletir. Alıcı tarafında oluşturulan "Final Monitoring Station" arayüzü sayesinde, iletilen görüntü eşzamanlı olarak yeniden inşa edilirken; takımyıldız (constellation) diyagramı ve farklı SNR seviyeleri için Bit Hata Oranı (BER) analizi anlık olarak takip edilebilmektedir.

TEMEL İŞLEMLER VE ALGORİTMALAR:
1. Görüntü İşleme ve Paketleme: 256x256 RGB görüntü, her biri paket numarası ve toplam paket bilgisi içeren (Header) OFDM çerçevelerine (Payload) dönüştürülür.
2. Donanım Senkronizasyonu: Alınan sinyalde Zadoff-Chu dizisi tabanlı preamble tespiti yapılır ve Taşıyıcı Frekans Kayması (CFO) düzeltilerek çerçeve hizalaması sağlanır.
3. Kanal Kestirimi ve Faz İzleme: 8. semboldeki pilot değerleri kullanılarak kanal etkisi giderilir. Kalan faz kaymalarını önlemek için Karar Yönelimli Faz İzleme (Decision-Directed Phase Tracking) algoritması uygulanır.
4. Çift Kanallı Analiz (HW & AWGN): Donanımdan gelen ham veri ile constellation çizdirilirken, eşzamanlı olarak alınan temiz sinyal üzerine sentetik gürültü eklenerek sistemin gürültüye dayanıklılık (BER-SNR) eğrisi çıkarılır.
5. Otomatik Veri Kaydı: Hedeflenen çerçeve sayısına ulaşıldığında alınan görüntü, BER verileri (.mat) ve detaylı simülasyon raporu (.txt) tarih damgalı bir klasöre otomatik kaydedilir.

"Target Frames" değişkeni değiştirilerek BER-SNR eğrisi çizdirmek için alınması gereken toplam Frame sayısı belirtilir. Belirtilen Frame sayısı alındıktan sonra eğer alınması istenen fotoğraf tam olarak decode edilemese bile sistem BER-SNR çizimini tamamlar ancak Frame almaya devam ederek fotoğrafın hatasız bir şekilde decode edilmesini sağlar.

----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

======================================================================
SISO CP-OFDM: REAL-TIME IMAGE TRANSMISSION AND PERFORMANCE ANALYSIS (CONSTELLATION & BER-SNR)
======================================================================

[EN]
DESCRIPTION:
This project features a comprehensive MATLAB implementation of a real-time Single-Input Single-Output (SISO) CP-OFDM communication system operating over Software Defined Radio (SDR - USRP B200) hardware. The system segments a 256x256 RGB image into packets and transmits them wirelessly via SDR. Through the "Final Monitoring Station" interface at the receiver, the transmitted image is reconstructed in real-time while providing instantaneous visualization of the constellation diagram and Bit Error Rate (BER) performance across various SNR levels.

CORE OPERATIONS AND ALGORITHMS:
1. Image Processing and Packetization: The 256x256 RGB image is converted into OFDM frames consisting of headers (Frame ID and Total Frames) and data payloads.
2. Hardware Synchronization: The receiver employs Zadoff-Chu sequence-based preamble detection and Carrier Frequency Offset (CFO) correction to ensure precise frame alignment.
3. Channel Estimation and Phase Tracking: Channel effects are mitigated using pilot values in the 8th symbol. A Decision-Directed Phase Tracking algorithm is implemented to eliminate residual phase rotations.
4. Dual-Channel Analysis (HW & AWGN): While the constellation is plotted from raw hardware data, synthetic noise is simultaneously applied to the received signal to generate the theoretical Bit Error Rate vs. SNR (BER-SNR) resilience curve.
5. Automated Data Logging: Upon reaching the target frame count, the reconstructed image, BER data (.mat), and a detailed simulation report (.txt) are automatically saved into a timestamped directory.

The "Target Frames" variable is adjusted to specify the total number of frames required to generate the BER-SNR curve. Once the specified frame count is reached, the system completes the BER-SNR analysis even if the target image has not been fully decoded; however, it continues to receive frames until the image is successfully and error-free decoded.
