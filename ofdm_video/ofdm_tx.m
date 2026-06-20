%% ========================================================================
%  SISO CP-OFDM Transmitter - HIGH QUALITY (160x160, 15 FPS)
%  =======================================================================
clear; clc; close all;

params = OFDM_define_params();

%% 1. Video Hazırlama (Eşit Zamanlı Örnekleme)
fprintf('Video dosyası aranıyor ve yüksek kalitede örnekleniyor...\n');
video_resolution = [160, 160]; % [KALİTE ARTTI]
num_channels = 3; 
hedef_kare_sayisi = 135; % [AKICILIK ARTTI] 9 saniye * 15 FPS = 135 Kare

video_data = zeros(video_resolution(1), video_resolution(2), num_channels, hedef_kare_sayisi, 'uint8');

try
    video_dosyasi = 'video2.mp4'; % Kendi videonun adını buraya yaz
    v = VideoReader(video_dosyasi);
    
    zaman_adimi = v.Duration / hedef_kare_sayisi;
    
    for k = 1:hedef_kare_sayisi
        zaman_noktasi = (k-1) * zaman_adimi;
        if zaman_noktasi >= v.Duration, zaman_noktasi = v.Duration - 0.05; end
        v.CurrentTime = zaman_noktasi;
        
        frame = readFrame(v);
        video_data(:,:,:,k) = imresize(frame, video_resolution);
    end
    num_frames_in_video = hedef_kare_sayisi;
    fprintf('Harika! "%s" %d kare olarak yüksek kalitede örneklendi.\n', video_dosyasi, num_frames_in_video);
catch
    error('Video bulunamadı! Lütfen senin_videon.mp4 adını kontrol et.');
end

%% 2. Tüm Videoyu Sinyale Dönüştürme (Hızlı Paketleme)
fprintf('Renkli video kareleri paketleniyor (Boyut arttı, lütfen bekleyin)...\n');
total_packets_expected = num_frames_in_video * ceil((prod(video_resolution) * num_channels * 8) / params.payload_bits);
Tx_Cell_Array = cell(total_packets_expected, 1); 
packet_counter = 1;

for v_idx = 1:num_frames_in_video
    current_img = video_data(:,:,:,v_idx);
    img_bin = de2bi(current_img(:), 8, 'left-msb'); 
    frameBitStream = reshape(img_bin.', [], 1); 
    
    total_image_bits = length(frameBitStream);
    total_packets_for_frame = ceil(total_image_bits / params.payload_bits);
    pad_len = (total_packets_for_frame * params.payload_bits) - total_image_bits;
    frameBitStream = [frameBitStream; zeros(pad_len, 1)];
    
    for pkt_idx = 1:total_packets_for_frame
        header_vid = de2bi(v_idx, 16, 'left-msb')';
        header_pkt = de2bi(pkt_idx, 16, 'left-msb')';
        header_tot = de2bi(total_packets_for_frame, 16, 'left-msb')';
        
        start_idx = (pkt_idx - 1) * params.payload_bits + 1;
        end_idx   = pkt_idx * params.payload_bits;
        payload   = frameBitStream(start_idx:end_idx);
        
        pkt_data_bits = [header_vid; header_pkt; header_tot; payload];
        
        x = qammod(pkt_data_bits, params.M_mod, 'InputType', 'bit', 'UnitAveragePower', true);
        X_TF = zeros(params.M, params.N);
        X_TF(params.dataRows, params.np) = params.pilotValue / sqrt(params.Md);
        x_mat = reshape(x, params.Md, params.N - 1);   
        X_TF(params.dataRows, params.dataSymCols) = x_mat;
        
        [s_ofdm, ~] = OFDM_modulation(params.N, params.M, params.Ncp, X_TF);
        s_ofdm_norm = s_ofdm / max(abs(s_ofdm)); 
        
        frameWave = [params.preamble; zeros(params.Nzp, 1); s_ofdm_norm; s_ofdm_norm];
        guard_zeros = zeros(ceil(params.Fs * 0.001), 1); 
        Tx_Cell_Array{packet_counter} = [frameWave; guard_zeros] * 0.9;
        packet_counter = packet_counter + 1;
    end
    if mod(v_idx, 10) == 0, fprintf('Paketleme: Kare %d / %d...\n', v_idx, num_frames_in_video); end
end

Tx_Cell_Array = Tx_Cell_Array(1:packet_counter-1);
Tx_Video_Wave = cell2mat(Tx_Cell_Array);

% [ÖNEMLİ BİLGİ] Vericinin havada kalacağı süreyi buraya yazdırıyoruz
fprintf('\n>>> DİKKAT: Video Sinyali Hazır! Toplam İletim Süresi: %.2f saniye. <<<\n', length(Tx_Video_Wave)/params.Fs);

%% 3. USRP Yayını
connectedRadios = findsdru;
radio = comm.SDRuTransmitter('Platform', 'B200', 'SerialNum', connectedRadios(1).SerialNum, ...
    'MasterClockRate', params.MasterClockRate, 'CenterFrequency', params.rfTxFreq, ...
    'Gain', params.USRPGain, 'InterpolationFactor', params.MasterClockRate / params.Fs);

fprintf('=== Video Akışı Başladı ===\nDurdurmak için Ctrl+C\n');
try, while true, step(radio, Tx_Video_Wave); end, catch, release(radio); end