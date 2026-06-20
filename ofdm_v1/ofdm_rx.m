%% ========================================================================
%  SISO CP-OFDM Receiver - PURE HARDWARE PERFORMANCE
%  ========================================================================
clear; clc; close all;

params         = OFDM_define_params();
N              = params.N;
M              = params.M;
Ncp            = params.Ncp;
pilotValue     = params.pilotValue;
M_mod          = params.M_mod;
N_bits_perfram = params.N_bits_perfram;
preamble       = params.preamble;
rfTxFreq       = params.rfTxFreq;
Fs             = params.Fs;
MasterClockRate = params.MasterClockRate;
ofdmLen        = params.ofdmLen;
unitFrame      = params.unitFrame;

pLen          = length(preamble);
matchedFilter = conj(preamble(end:-1:1));
halfLen       = floor(pLen / 2);
preamble_h1   = preamble(1:halfLen);
preamble_h2   = preamble(halfLen+1:2*halfLen);

data_info_bit = OFDM_generate_data_bits(params);

%% SDRu Kurulumu
connectedRadios = findsdru;
if ~isempty(connectedRadios) && ~isempty(connectedRadios(1).Platform)
    rxPlat = connectedRadios(1).Platform; 
    rxSerial = connectedRadios(1).SerialNum;
else
    rxPlat = 'B200'; 
    rxSerial = '31C47B7';
end

radio = comm.SDRuReceiver('Platform', rxPlat,  ...
    'SerialNum', rxSerial, ...
    'MasterClockRate', MasterClockRate, 'CenterFrequency', rfTxFreq, ...
    'Gain', params.RxGain, 'DecimationFactor', MasterClockRate / Fs, ...
    'SamplesPerFrame', 4 * unitFrame, 'OutputDataType', 'double');
radio.EnableBurstMode = true; radio.NumFramesInBurst = 1;

Target_Frames = 400;
frameCount    = 0;

% Zamana bağlı donanım BER değerlerini tutacağımız dizi
hw_ber_history = zeros(1, Target_Frames);

%Toplam BER için sayaçlar
total_hw_bitErrors = 0;
total_hw_bits      = 0;

hFig = figure('Name', 'OFDM Saf Donanım Performansı', 'Position', [100 100 1200 500]);
fprintf('====== OFDM Saf Donanım Testi Başlıyor ======\n');

while frameCount < Target_Frames
    [rxSig, len, ~] = radio();
    if len <= 0, continue; end
    
    sigRMS   = sqrt(mean(abs(rxSig).^2));
    mfOut = abs(conv(rxSig, matchedFilter));
    [maxMF, bestPeak] = max(mfOut(1:length(rxSig)));
    esik = 0.20 * sigRMS * pLen;
    if maxMF < esik, continue; end
    
    preambleStart = bestPeak - pLen + 1;
    if preambleStart < 1 || bestPeak > length(rxSig), continue; end
    
    rxPreamble = rxSig(preambleStart:bestPeak);
    phaseDiff  = angle(sum(rxPreamble(halfLen+1:2*halfLen) .* conj(preamble_h2)) * ...
                 conj(sum(rxPreamble(1:halfLen) .* conj(preamble_h1))));
    cfo_est    = phaseDiff * Fs / (2 * pi * halfLen);
    t_vec      = (0:length(rxSig)-1).' / Fs;
    rxSig_corr = rxSig .* exp(-1j * 2 * pi * cfo_est * t_vec);
    
    best_offset = 0; best_h = 0;
    for offset = -3:3
        frameStart = bestPeak + params.Nzp + 1 + offset;
        if frameStart + ofdmLen - 1 > length(rxSig_corr), continue; end
        tempOFDM = rxSig_corr(frameStart : frameStart + ofdmLen - 1);
        temp_Y   = OFDM_demodulation(N, M, Ncp, tempOFDM);
        p_energy = mean(abs(temp_Y(params.dataRows, params.np)));
        if p_energy > best_h
            best_h      = p_energy;
            best_offset = offset;
        end
    end
    if best_h == 0, continue; end
    
    frameStart     = bestPeak + params.Nzp + 1 + best_offset;
    clean_tempOFDM = rxSig_corr(frameStart : frameStart + ofdmLen - 1);
    clean_Y  = OFDM_demodulation(N, M, Ncp, clean_tempOFDM);
    
    %% --- DONANIM EŞİTLEME VE FAZ İZLEME ---
    tx_pilot_norm = pilotValue / sqrt(params.Md);
    H_est_hw = clean_Y(params.dataRows, params.np) / tx_pilot_norm;
    Y_data_hw = clean_Y(params.dataRows, params.dataSymCols);
    Y_eq_hw   = Y_data_hw ./ H_est_hw;
    
    % Residual CFO için Karar Yönelimli Faz İzleme
    Y_eq_hw_corr = zeros(size(Y_eq_hw));
    for col = 1:size(Y_eq_hw, 2)
        sym_hw = Y_eq_hw(:, col);
        decs = qammod(qamdemod(sym_hw, M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
        phase_err = angle(mean(sym_hw .* conj(decs)));
        Y_eq_hw_corr(:, col) = sym_hw .* exp(-1j * phase_err);
    end
    
    xr_hw = reshape(Y_eq_hw_corr, [], 1);
    data_est_bit_hw = qamdemod(xr_hw, M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
    
    hw_bitErrors    = sum(xor(data_est_bit_hw, data_info_bit));
    hw_inst_BER     = hw_bitErrors / N_bits_perfram;
    
    % Frame verisini kaydet
    frameCount      = frameCount + 1;
    hw_ber_history(frameCount) = hw_inst_BER;

    % Kümülatif Toplam BER Hesaplaması
    total_hw_bitErrors = total_hw_bitErrors + hw_bitErrors;
    total_hw_bits      = total_hw_bits + N_bits_perfram;
    hw_total_BER       = total_hw_bitErrors / total_hw_bits;

    %% --- GÖRSELLEŞTİRME ---
    % Konsol çıktısı güncellendi: Anlık BER ve Toplam BER yan yana
    fprintf('[Frame %03d/%03d] | Anlık BER: %.3e | Toplam BER: %.3e | CFO: %5.1f Hz\n', ...
            frameCount, Target_Frames, hw_inst_BER, hw_total_BER, cfo_est);
            
    if isvalid(hFig)
        % 1. Takımyıldızı (Constellation)
        subplot(1,2,1);
        plot(xr_hw,'r.'); hold on;
        ref = qammod((0:M_mod-1)', M_mod, 'UnitAveragePower', true);
        plot(ref,'ko','LineWidth',2); hold off;
        % Panel başlığı güncellendi
        title(sprintf('Donanım Constellation\nAnlık BER: %.2e | Toplam BER: %.2e', hw_inst_BER, hw_total_BER));
        grid on; axis([-2 2 -2 2]); axis equal;
        
        % 2. Zamana Bağlı Anlık BER (Frame-by-Frame)
        subplot(1,2,2);
        plot(1:frameCount, hw_ber_history(1:frameCount), '-bo', 'LineWidth', 1.5, 'MarkerSize', 4, 'MarkerFaceColor', 'b');
        grid on;
        title(sprintf('Zamana Bağlı Donanım BER\nToplanan Frame: %d/%d', frameCount, Target_Frames));
        xlabel('Frame Numarası'); ylabel('Donanım Anlık BER');
        
        % Dinamik Eksen Ayarı
        max_ber = max(hw_ber_history(1:frameCount));
        if max_ber == 0
            ylim([-0.01 0.1]); 
        else
            ylim([-0.01 max_ber * 1.2]);
        end
        xlim([1 max(2, frameCount)]);
        drawnow;
    end
end

fprintf('\n====== VERİ TOPLAMA BİTTİ ======\n');
fprintf('Nihai Toplam BER: %.3e (%d hata / %d bit)\n', hw_total_BER, total_hw_bitErrors, total_hw_bits);

if exist('radio','var'), release(radio); end