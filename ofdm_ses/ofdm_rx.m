%% ========================================================================
%  SISO CP-OFDM Unified Receiver - ANTI-NOISE AUDIO PLAYER
%  ========================================================================
clear; clc; close all;

params = OFDM_define_params();
N = params.N; M = params.M; Ncp = params.Ncp; M_mod = params.M_mod;
Fs = params.Fs; pLen = length(params.preamble); ofdmLen = params.ofdmLen;
matchedFilter = conj(params.preamble(end:-1:1));
halfLen = floor(pLen / 2); preamble_h1 = params.preamble(1:halfLen); preamble_h2 = params.preamble(halfLen+1:end);

%% 1. Kayıt
radio = comm.SDRuReceiver('Platform', 'B200', 'SerialNum', findsdru().SerialNum, ...
    'MasterClockRate', params.MasterClockRate, 'CenterFrequency', params.rfTxFreq, 'Gain', params.RxGain, ...
    'DecimationFactor', params.MasterClockRate / Fs, 'SamplesPerFrame', 10000, 'OutputDataType', 'double'); 

Kayit_Suresi = 30; % Sesin uzunluğuna göre ayarla
raw_rx = zeros(Kayit_Suresi * Fs, 1); alinan = 0;
fprintf('====== %d Saniye Kayıt Yapılıyor ======\n', Kayit_Suresi);
while alinan < length(raw_rx)
    [rxSig, len] = radio();
    if len > 0
        v_rx = rxSig(1:len);
        if alinan + len > length(raw_rx), v_rx = v_rx(1:length(raw_rx)-alinan); end
        raw_rx(alinan+1 : alinan+length(v_rx)) = v_rx; alinan = alinan + length(v_rx);
    end
end
release(radio); fprintf('Kayıt Bitti. Temizleme Başlıyor...\n');

%% 2. Robust Çözümleme
mfOut = abs(conv(raw_rx, matchedFilter));
sigRMS = sqrt(mean(abs(raw_rx).^2));
[~, locs] = findpeaks(mfOut, 'MinPeakHeight', 0.45 * sigRMS * pLen, 'MinPeakDistance', params.unitFrame * 0.8);

audio_buffer = []; locked_pkts = 0;

for i = 1:length(locs)
    bestP = locs(i);
    if bestP - pLen + 1 < 1 || bestP + ofdmLen + params.Nzp + 2 > length(raw_rx), continue; end
    
    % CFO Düzeltme
    rxPre = raw_rx(bestP-pLen+1 : bestP);
    cfo = angle(sum(rxPre(halfLen+1:end) .* conj(preamble_h2)) * conj(sum(rxPre(1:halfLen) .* conj(preamble_h1)))) * Fs / (2 * pi * halfLen);
    
    % Robust Sync (Pilot Enerjisi Kontrolü)
    b_en = 0; b_off = 0;
    for off = -2:2
        f_s = bestP + params.Nzp + 1 + off;
        cY = OFDM_demodulation(N, M, Ncp, raw_rx(f_s : f_s + ofdmLen - 1) .* exp(-1j * 2 * pi * cfo * ((0:ofdmLen-1).'/Fs)));
        en = mean(abs(cY(params.dataRows, params.np)).^2);
        if en > b_en, b_en = en; b_off = off; end
    end
    
    % Demodülasyon
    f_s = bestP + params.Nzp + 1 + b_off;
    cY = OFDM_demodulation(N, M, Ncp, raw_rx(f_s : f_s + ofdmLen - 1) .* exp(-1j * 2 * pi * cfo * ((0:ofdmLen-1).'/Fs)));
    H = cY(params.dataRows, params.np) / (params.pilotValue / sqrt(params.Md));
    Y_eq = cY(params.dataRows, params.dataSymCols) ./ H;
    
    % Faz Düzeltme
    for col = 1:size(Y_eq, 2)
        decs = qammod(qamdemod(Y_eq(:, col), M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
        Y_eq(:, col) = Y_eq(:, col) .* exp(-1j * angle(mean(Y_eq(:, col) .* conj(decs))));
    end
    
    bits = qamdemod(reshape(Y_eq, [], 1), M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
    pid = bi2de(bits(17:32)', 'left-msb'); tot = bi2de(bits(33:48)', 'left-msb');
    
    % [SİHİRLİ DOKUNUŞ 1] Buffer'ı Sessizlik (128) ile Başlat
    if locked_pkts == 0 && tot > 0 && tot < 65000
        locked_pkts = tot;
        sessizlik_bits = repmat([1;0;0;0;0;0;0;0], (tot * params.payload_bits)/8, 1);
        audio_buffer = sessizlik_bits;
    end
    
    if pid > 0 && pid <= locked_pkts
        s_idx = (pid - 1) * params.payload_bits + 1;
        audio_buffer(s_idx : s_idx + params.payload_bits - 1) = bits(49:end);
    end
end

%% 3. DSP Filtreleme ve Kayıt
y_rec_u8 = bi2de(reshape(audio_buffer, 8, []).', 'left-msb');
y_rec = (double(y_rec_u8) / 127.5) - 1;

% [SİHİRLİ DOKUNUŞ 2] Medyan Filtresi ile "Pıt/Çıt" seslerini yok et
fprintf('Cızırtılar filtreleniyor...\n');
y_clean = medfilt1(y_rec, 5); 

% Ses Seviyesi Normalizasyonu
y_clean = y_clean / max(abs(y_clean));

sound(y_clean, 8000);
klasor = 'Alinan_Sesler_Arsivi'; if ~exist(klasor, 'dir'), mkdir(klasor); end
dosya = sprintf('%s/SDR_Ses_Temiz_%s.wav', klasor, datestr(now, 'HHMMSS'));
audiowrite(dosya, y_clean, 8000);
fprintf('Temiz ses kaydedildi: %s\n', dosya);