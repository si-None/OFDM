%% ========================================================================
%  SISO CP-OFDM Transmitter - 256x256 RGB Image Transmission
%  =======================================================================
clear; clc; close all;

params = OFDM_define_params();

%% 1. Görüntü Hazırlama (256x256 Renkli)
fprintf('Görüntü 256x256 Renkli (RGB) olarak işleniyor...\n');
img_size = [256, 256]; 

try
    img = imread('resim4.jpeg'); 
    img = imresize(img, img_size);
    % Resim siyah-beyazsa RGB'ye çevir (Güvenlik)
    if size(img, 3) == 1
        img = cat(3, img, img, img);
    end
catch
    warning('peppers.png bulunamadı. Rastgele renkli gürültü iletiliyor.');
    img = uint8(255 * rand([img_size, 3])); 
end

% Pikselleri bitlere çevir (img(:) 3 kanalı da otomatik dizecek)
img_bin = de2bi(img(:), 8, 'left-msb'); 
txBitStream = reshape(img_bin.', [], 1); 

total_image_bits = length(txBitStream);
total_frames = ceil(total_image_bits / params.payload_bits);

% Son paketin tam dolması için Padding (sıfır dolgusu)
pad_len = (total_frames * params.payload_bits) - total_image_bits;
txBitStream = [txBitStream; zeros(pad_len, 1)];

fprintf('Toplam %d piksel (%d bit) -> %d OFDM Frame iletilecek.\n', ...
        prod(img_size)*3, total_image_bits, total_frames);

%% 2. Sinyal Oluşturma (Tüm Frame'leri Tek Vektörde Toplama)
Tx_Image_Wave = [];
for frame_idx = 1:total_frames
    % Header Oluştur
    header_id  = de2bi(frame_idx, 16, 'left-msb')';
    header_tot = de2bi(total_frames, 16, 'left-msb')';
    
    % İlgili Payload'u Çek
    start_idx = (frame_idx - 1) * params.payload_bits + 1;
    end_idx   = frame_idx * params.payload_bits;
    payload   = txBitStream(start_idx:end_idx);
    
    % Birleştir: Header + Payload
    frame_data_bits = [header_id; header_tot; payload];
    
    % Modülasyon
    x = qammod(frame_data_bits, params.M_mod, 'InputType', 'bit', 'UnitAveragePower', true);
    X_TF = zeros(params.M, params.N);
    X_TF(params.dataRows, params.np) = params.pilotValue / sqrt(params.Md);
    x_mat = reshape(x, params.Md, params.N - 1);   
    X_TF(params.dataRows, params.dataSymCols) = x_mat;
    
    [s_ofdm, ~] = OFDM_modulation(params.N, params.M, params.Ncp, X_TF);
    
    % Zarf ve Preamble
    s_ofdm_norm = s_ofdm / max(abs(s_ofdm)); 
    frameWave = [params.preamble; zeros(params.Nzp, 1); s_ofdm_norm; s_ofdm_norm];
    
    Tx_Image_Wave = [Tx_Image_Wave; frameWave * 0.9]; % Doyumu önle
end

%% 3. USRP Yayını
connectedRadios = findsdru;
radio = comm.SDRuTransmitter('Platform', 'B200', ...
    'SerialNum', connectedRadios(1).SerialNum, ...
    'MasterClockRate', params.MasterClockRate, ...
    'CenterFrequency', params.rfTxFreq, ...
    'Gain', params.USRPGain, ...
    'InterpolationFactor', params.MasterClockRate / params.Fs);

fprintf('=== 256x256 Renkli Görüntü Yayını Başladı ===\nDurdurmak için Ctrl+C\n');
try
    while true
        step(radio, Tx_Image_Wave); 
    end
catch
    release(radio);
    fprintf('\nYayın durduruldu.\n');
end