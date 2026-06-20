%% ========================================================================
%  SISO CP-OFDM Transmitter - Multimedia (Metin + Resim) + FEC
%  Dinamik Header & Kenarı Çivilenmiş Tarak Pilot Dizilimi
%  ========================================================================
clear; clc; close all;

params = OFDM_define_params();

%% 1. Metin Verisini Hazırlama 
txt_msg = 'OFDM MULTIMEDIA'; 
L_chars = length(txt_msg);

if L_chars > floor(params.payload_bits / 8)
    txt_msg = txt_msg(1:floor(params.payload_bits / 8));
    L_chars = length(txt_msg);
end

txt_bin = de2bi(int8(txt_msg), 8, 'left-msb');
txt_base = reshape(txt_bin.', [], 1); 

bits_remaining = params.payload_bits - length(txt_base);
rng(1911); 
prbs_pad = randi([0 1], bits_remaining, 1);

txt_payload = [txt_base; prbs_pad];

header_txt = [de2bi(0, 8, 'left-msb'), de2bi(L_chars, 16, 'left-msb'), de2bi(0, 8, 'left-msb')].';
frame_txt_bits = [header_txt; txt_payload];

%% 2. Resim Verisini Hazırlama 
try
    img = imread('resim7.jpg');
    img = imresize(img, params.img_size);
    if size(img, 3) == 1, img = cat(3, img, img, img); end
    img_bin = de2bi(img(:), 8, 'left-msb');
    img_bitstream = reshape(img_bin.', [], 1);
    
    total_needed_bits = params.total_img_frames * params.payload_bits;
    if length(img_bitstream) < total_needed_bits
        img_bitstream = [img_bitstream; zeros(total_needed_bits - length(img_bitstream), 1)];
    end
    
    fprintf('Resim yüklendi. Toplam %d frame olarak iletilecek.\n', params.total_img_frames);
catch
    error('Resim bulunamadı!');
end

%% 3. USRP Kurulumu
connectedRadios = findsdru;
if ~isempty(connectedRadios) && ~isempty(connectedRadios(1).Platform)
    txPlat = connectedRadios(1).Platform; 
    txSerial = connectedRadios(1).SerialNum;
else
    txPlat = 'B200'; 
    txSerial = '31C47B7'; 
end

radio = comm.SDRuTransmitter('Platform', txPlat, ...
    'SerialNum', txSerial, ...
    'MasterClockRate', params.MasterClockRate, ...
    'CenterFrequency', params.rfTxFreq, ...
    'Gain', params.USRPGain, ...
    'InterpolationFactor', params.MasterClockRate / params.Fs);

fprintf('=== OFDM Multimedya Yayını Başladı ===\nDurdurmak için Ctrl+C\n');

img_frame_idx = 1;

try
    while true
        % --- A. Metin Frame İletimi ---
        encoded_txt_bits = convenc(frame_txt_bits, params.trellis); 
        x_txt = qammod(encoded_txt_bits, params.M_mod, 'InputType', 'bit', 'UnitAveragePower', true);
        
        X_TF_txt = zeros(params.M, params.N);
        X_TF_txt(params.dataRows(params.pilotIdx), :) = params.pilotValue / sqrt(params.numDataSubcarriers);
        x_txt_matrix = reshape(x_txt, params.numDataSubcarriers, params.N);
        X_TF_txt(params.dataRows(params.dataIdx), :) = x_txt_matrix;
        
        [s_txt, ~] = OFDM_modulation(params.N, params.M, params.Ncp, X_TF_txt);
        s_txt = s_txt / max(abs(s_txt));
        TxWave_txt = [params.preamble; zeros(params.Nzp, 1); s_txt; s_txt] * 0.9;
        step(radio, TxWave_txt);
        
        % --- B. Resim Frame İletimi ---
        start_idx = (img_frame_idx - 1) * params.payload_bits + 1;
        end_idx   = img_frame_idx * params.payload_bits;
        
        img_payload = img_bitstream(start_idx:end_idx);
        header_img = [de2bi(1, 8, 'left-msb'), de2bi(img_frame_idx, 16, 'left-msb'), de2bi(0, 8, 'left-msb')].';
        frame_img_bits = [header_img; img_payload];
        
        encoded_img_bits = convenc(frame_img_bits, params.trellis); 
        x_img = qammod(encoded_img_bits, params.M_mod, 'InputType', 'bit', 'UnitAveragePower', true);
        
        X_TF_img = zeros(params.M, params.N);
        X_TF_img(params.dataRows(params.pilotIdx), :) = params.pilotValue / sqrt(params.numDataSubcarriers);
        x_img_matrix = reshape(x_img, params.numDataSubcarriers, params.N);
        X_TF_img(params.dataRows(params.dataIdx), :) = x_img_matrix;
        
        [s_img, ~] = OFDM_modulation(params.N, params.M, params.Ncp, X_TF_img);
        s_img = s_img / max(abs(s_img));
        TxWave_img = [params.preamble; zeros(params.Nzp, 1); s_img; s_img] * 0.9;
        step(radio, TxWave_img);
        
        img_frame_idx = img_frame_idx + 1;
        if img_frame_idx > params.total_img_frames, img_frame_idx = 1; end
    end
catch
    release(radio);
    fprintf('Yayın durduruldu.\n');
end