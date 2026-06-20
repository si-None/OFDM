%% ========================================================================
%  SISO CP-OFDM Transmitter - Continuous Mode (Nihai Akademik Versiyon)
%  Enerji Korunumu (Energy Conservation) İle PAPR Kontrolü Sağlanmıştır.
%  ========================================================================
clear; clc; close all;

params        = OFDM_define_params();
data_info_bit = OFDM_generate_data_bits(params);

%% ====================== Modülasyon ve TF Grid Oluşturma ================
x = qammod(data_info_bit, params.M_mod, 'InputType', 'bit', 'UnitAveragePower', true);

% Grid: M x N  (satır = taşıyıcı, sütun = OFDM sembolü)
X_TF = zeros(params.M, params.N);

% [KRİTİK]: Pilot sütunu. Toplam pilot enerjisi OTFS ile aynı olacak şekilde
% sqrt(Md) değerine bölünerek alt taşıyıcılara paylaştırılır. (Enerji Korunumu)
X_TF(params.dataRows, params.np) = params.pilotValue / sqrt(params.Md);

% Veri sütunları: geri kalan N-1 sembol
x_mat = reshape(x, params.Md, params.N - 1);   
X_TF(params.dataRows, params.dataSymCols) = x_mat;

%% ====================== Zaman Sinyali ==================================
[s_ofdm, ~] = OFDM_modulation(params.N, params.M, params.Ncp, X_TF);

%% ====================== Frame Yapısı ===================================
s_ofdm_norm = s_ofdm / max(abs(s_ofdm));   % OFDM zirvesi = 1 
TxWave = [params.preamble; zeros(params.Nzp, 1); s_ofdm_norm; s_ofdm_norm];
TxWave = TxWave * 0.9;                     % USRP'yi doyuma sokmamak için 0.9

%% ====================== USRP İletimi ===================================
connectedRadios = findsdru;
radio = comm.SDRuTransmitter('Platform', 'B200', ...
    'SerialNum', connectedRadios(1).SerialNum, ...
    'MasterClockRate', params.MasterClockRate, ...
    'CenterFrequency', params.rfTxFreq, ...
    'Gain', params.USRPGain, ...
    'InterpolationFactor', params.MasterClockRate / params.Fs);

fprintf('=== OFDM Yayın Başladı (Enerji Korumalı) ===\nDurdurmak için Ctrl+C\n');

try
    while true
        step(radio, TxWave);
    end
catch
    release(radio);
    fprintf('Yayın durduruldu.\n');
end