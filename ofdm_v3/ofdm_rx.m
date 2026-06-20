%% ========================================================================
%  SISO CP-OFDM Receiver - TWIN PIPELINE (GÜNCELLENMİŞ VERSİYON)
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
    ... % [cite: 1]
    'SamplesPerFrame', 4 * unitFrame, 'OutputDataType', 'double');
radio.EnableBurstMode = true; 
radio.NumFramesInBurst = 1;

%% Kayıt Klasörü ve Değişkenler
Target_Frames = 2000;
frameCount    = 0;
total_hw_bitErrors = 0;
total_hw_bits      = 0;

SNR_dB_array = 0:5:40; 
total_errs_curve = zeros(1, length(SNR_dB_array));
ber_curve        = zeros(1, length(SNR_dB_array));

timestamp = datestr(now, 'yyyy-mm-dd_HH-MM-SS');
folderName = sprintf('OFDM_Test_Results_%s', timestamp);
mkdir(folderName);

logFile = fullfile(folderName, 'Received_Data.txt');
fid = fopen(logFile, 'w');
fprintf(fid, 'OFDM Metin İletim ve Performans Testi - %s\n', timestamp);
fprintf(fid, '----------------------------------------------------------\n');

hFig = figure('Name', 'OFDM Analizi', 'Position', [100 100 1200 600], 'Color', 'k');
set(hFig, 'InvertHardcopy', 'off'); 

fprintf('====== OFDM Analiz ve Veri Kaydı Başlıyor ======\n');

while frameCount < Target_Frames
    [rxSig, len, ~] = radio();
    if len <= 0, continue; end
    
    sigRMS = sqrt(mean(abs(rxSig).^2));
    mfOut = abs(conv(rxSig, matchedFilter));
    [maxMF, bestPeak] = max(mfOut(1:length(rxSig)));
    esik = 0.40 * sigRMS * pLen;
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
            best_h = p_energy;
            best_offset = offset;
        end
    end
    if best_h == 0, continue; end
    
    frameStart     = bestPeak + params.Nzp + 1 + best_offset;
    clean_tempOFDM = rxSig_corr(frameStart : frameStart + ofdmLen - 1);
    frameCount = frameCount + 1;

    %% HAT 1: HAM SİNYAL İŞLEME VE BER HESABI
    clean_Y = OFDM_demodulation(N, M, Ncp, clean_tempOFDM);
    tx_pilot_norm = pilotValue / sqrt(params.Md);
    H_est_hw = clean_Y(params.dataRows, params.np) / tx_pilot_norm;
    Y_data_hw = clean_Y(params.dataRows, params.dataSymCols);
    Y_eq_hw   = Y_data_hw ./ H_est_hw;
    
    Y_eq_hw_corr = zeros(size(Y_eq_hw));
    for col = 1:size(Y_eq_hw, 2)
        sym_hw = Y_eq_hw(:, col);
        decs = qammod(qamdemod(sym_hw, M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
        phase_err = angle(mean(sym_hw .* conj(decs)));
        Y_eq_hw_corr(:, col) = sym_hw .* exp(-1j * phase_err);
    end
    
    xr_hw = reshape(Y_eq_hw_corr, [], 1);
    data_est_bit_hw = qamdemod(xr_hw, M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
    
    hw_errors = sum(xor(data_est_bit_hw, data_info_bit));
    hw_inst_ber = hw_errors / N_bits_perfram;
    total_hw_bitErrors = total_hw_bitErrors + hw_errors;
    total_hw_bits = total_hw_bits + N_bits_perfram;
    hw_total_ber = total_hw_bitErrors / total_hw_bits;
    
    valid_length = floor(length(data_est_bit_hw) / 7) * 7;
    rx_matrix = reshape(data_est_bit_hw(1:valid_length), 7, []).';
    rx_text_full = char(bi2de(rx_matrix, 'left-msb')).';
    idx = regexp(rx_text_full(1:min(50, end)), ' \d{3}', 'once');
    
    if ~isempty(idx)
        base_message = rx_text_full(1 : idx - 1);
    else
        base_message = rx_text_full(1:10); 
    end
    decoded_message = sprintf('%s %03d', base_message, frameCount);

    output_str = sprintf('[Frame %03d/%d] | FRAME BER: %.2e | CFO: %5.1f Hz | Metin: %s', ...
                         frameCount, Target_Frames, hw_inst_ber, cfo_est, decoded_message);
    fprintf('%s\n', output_str);
    fprintf(fid, '%s\n', output_str);

    %% HAT 2: SANAL AWGN SÜPÜRMESİ
    for i = 1:length(SNR_dB_array)
        snr_val = SNR_dB_array(i);
        noisy_OFDM = awgn(clean_tempOFDM, snr_val, 'measured');
        noisy_Y = OFDM_demodulation(N, M, Ncp, noisy_OFDM);
        H_est_n = noisy_Y(params.dataRows, params.np) / tx_pilot_norm;
        Y_eq_n = noisy_Y(params.dataRows, params.dataSymCols) ./ H_est_n;
        xr_noisy = reshape(Y_eq_n, [], 1); 
        noisy_bits = qamdemod(xr_noisy, M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
        total_errs_curve(i) = total_errs_curve(i) + sum(xor(noisy_bits, data_info_bit));
    end
    ber_curve = total_errs_curve ./ (frameCount * N_bits_perfram);

    %% GÖRSELLEŞTİRME
    if isvalid(hFig)
        subplot(1,2,1);
        plot(xr_hw,'r.'); hold on;
        ref = qammod((0:M_mod-1)', M_mod, 'UnitAveragePower', true);
        plot(ref,'ko','LineWidth',2); hold off;
        
        title({'Donanım Constellation', sprintf('Metin: %s', decoded_message)}, 'Color', 'w', 'FontSize', 12);
        grid on; set(gca, 'Color', [0.05 0.05 0.05], 'XColor', 'w', 'YColor', 'w');
        axis([-2 2 -2 2]); axis equal;
        
        subplot(1,2,2);
        semilogy(SNR_dB_array, ber_curve, '-bo', 'LineWidth', 2, 'MarkerFaceColor', 'b');
        grid on; set(gca, 'Color', [0.05 0.05 0.05], 'XColor', 'w', 'YColor', 'w');
        yticks(10.^(-6:1:0));
        
        title({'Real-Time BER vs SNR', sprintf('Frame: %d/%d | Toplam BER: %.2e', frameCount, Target_Frames, hw_total_ber)}, 'Color', 'w', 'FontSize', 12);
        xlabel('SNR (dB)', 'Color', 'w'); ylabel('BER', 'Color', 'w'); ylim([1e-6 1]);
        drawnow;
    end
end

%% Final Özet ve Kayıt
final_ber = total_hw_bitErrors / total_hw_bits;
summary_str = sprintf('\n====== VERİ TOPLAMA BİTTİ ======\nNihai Toplam BER: %.3e\nToplam Hata: %d\nToplam Bit: %d\n', ...
                      final_ber, total_hw_bitErrors, total_hw_bits);
fprintf('%s', summary_str);
fprintf(fid, '%s', summary_str);
fclose(fid);

% --- [YENİ]: OFDM_BER_Verileri.txt Oluşturma ---
berFileID = fopen(fullfile(folderName, 'OFDM_BER_Verileri.txt'), 'w');
fprintf(berFileID, 'OFDM BER Performans Sonuclari\n');
fprintf(berFileID, 'Klasor: %s\n', folderName);
fprintf(berFileID, 'Tarih : %s\n', datestr(now, 'dd-mmm-yyyy HH:MM:SS'));
fprintf(berFileID, '-------------------------------------------\n');
fprintf(berFileID, 'Gonderilen Toplam Bit: %d\n\n', total_hw_bits);
fprintf(berFileID, '%-10s %-15s\n', 'SNR (dB)', 'BER');
fprintf(berFileID, '---------- ----------\n');
for i = 1:length(SNR_dB_array)
    fprintf(berFileID, '%-10d %.6e\n', SNR_dB_array(i), ber_curve(i));
end
fclose(berFileID);
% -----------------------------------------------

% Görsel Kaydı
drawnow;
pause(0.5);
frame = getframe(hFig);
imwrite(frame.cdata, fullfile(folderName, 'OFDM_BER_Grafik.png'));

% .MAT Kaydı
matFileName = fullfile(folderName, 'OFDM_BER_Results.mat');
save(matFileName, 'SNR_dB_array', 'ber_curve', 'final_ber', 'total_hw_bitErrors', 'total_hw_bits');

fprintf('Tüm veriler, metinler, grafik ve .MAT dosyası "%s" klasörüne kaydedildi.\n', folderName);

if exist('radio','var') 
    release(radio); 
end