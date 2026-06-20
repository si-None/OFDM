%% ========================================================================
%  SISO CP-OFDM Receiver - TEXT ONLY (NİHAİ MASTER SÜRÜM)
%  - Ağırlıklı Fit (SFO), Spline Temiz Kanal, Soft-Decision Viterbi
%  - Statik (Titremeyen) Yüksek Hızlı Arayüz Çizimi
%  ========================================================================
clear; clc; close all;
params         = OFDM_define_params();
N              = params.N;
M              = params.M;
Ncp            = params.Ncp;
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
radio.EnableBurstMode = true; 
radio.NumFramesInBurst = 1;

%% Kayıt Klasörü ve Değişkenler
Target_Frames = 4000;
frameCount    = 0;
total_hw_bitErrors = 0;
total_hw_bits      = 0;
SNR_dB_array = 5:5:35; 
total_errs_curve = zeros(1, length(SNR_dB_array));
ber_curve        = zeros(1, length(SNR_dB_array));
timestamp = datestr(now, 'yyyy-mm-dd_HH-MM-SS');
folderName = sprintf('OFDM_SFO_SoftDec_%s', timestamp);
mkdir(folderName);

logFile = fullfile(folderName, 'Received_Data.txt');
fid = fopen(logFile, 'w');
fprintf(fid, 'OFDM SFO Kompanzasyonlu Performans Testi - %s\n', timestamp);
fprintf(fid, '----------------------------------------------------------\n');

%% --- STATİK (TİTREMEYEN) GÖRSELLEŞTİRME HAZIRLIĞI ---
hFig = figure('Name', 'OFDM SFO Gelişmiş Analiz', 'Position', [100 100 1200 600], 'Color', 'k');
set(hFig, 'InvertHardcopy', 'off'); 

% 1. Takımyıldız Grafiğinin Kilitlenmesi
subplot(1,2,1);
hScatter = plot(0, 0, 'r.', 'MarkerSize', 8); hold on; % Veri için boş obje
ref = qammod((0:M_mod-1)', M_mod, 'UnitAveragePower', true);
plot(ref, 'ko', 'LineWidth', 2, 'MarkerSize', 10, 'MarkerFaceColor', 'y'); hold off;
hTitleConst = title('SFO Kompanzasyonlu Takımyıldız', 'Color', 'w', 'FontSize', 12);
grid on; set(gca, 'Color', [0.05 0.05 0.05], 'XColor', 'w', 'YColor', 'w');
axis([-2 2 -2 2]); axis square; % Çerçeveyi kare olarak sabitler (esnemeyi önler)

% 2. BER Eğrisi Grafiğinin Kilitlenmesi
subplot(1,2,2);
hBerPlot = semilogy(SNR_dB_array, zeros(size(SNR_dB_array)), '-bo', 'LineWidth', 2, 'MarkerFaceColor', 'b');
grid on; set(gca, 'Color', [0.05 0.05 0.05], 'XColor', 'w', 'YColor', 'w');
yticks(10.^(-6:1:0)); ylim([1e-6 1]); xlim([5 35]);
hTitleBer = title('BER vs SNR', 'Color', 'w', 'FontSize', 12);
xlabel('SNR (dB)', 'Color', 'w'); ylabel('BER', 'Color', 'w');

fprintf('====== SFO Düzeltmeli OFDM Analiz Süreci Başlıyor ======\n');
tx_pilot_norm = params.pilotValue / sqrt(params.N_pilot_per_sym);

%% --- ANA DÖNGÜ ---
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
        
        p_energy = mean(abs(temp_Y(params.pilotRows, 1)));
        if p_energy > best_h
            best_h = p_energy;
            best_offset = offset;
        end
    end
    if best_h == 0, continue; end
    
    frameStart     = bestPeak + params.Nzp + 1 + best_offset;
    clean_tempOFDM = rxSig_corr(frameStart : frameStart + ofdmLen - 1);
    frameCount = frameCount + 1;
    
    %% HAT 1: SFO VE DOĞRUSAL FAZ EĞİMİ DÜZELTME HATI
    clean_Y = OFDM_demodulation(N, M, Ncp, clean_tempOFDM);
    Y_eq_data_all = zeros(params.N_data_per_sym, params.N);
    
    H_clean_all = zeros(length(params.dataRows), params.N);
    
    for k = 1:params.N
        H_pilots = clean_Y(params.pilotRows, k) / tx_pilot_norm;
        % Spline enterpolasyon
        H_interpolated = interp1(params.pilotRows, H_pilots, params.dataRows, 'spline', 'extrap');
        H_clean_all(:, k) = H_interpolated(:); 
        
        Y_eq_sym = clean_Y(params.dataRows, k) ./ H_clean_all(:, k);
        [~, data_ind_in_rows] = ismember(params.dataDataRows, params.dataRows);
        Y_eq_data_all(:, k) = Y_eq_sym(data_ind_in_rows);
    end
    
    Y_eq_data_corr = zeros(size(Y_eq_data_all));
    freq_indices = (1:params.N_data_per_sym).'; 
    
    for k = 1:params.N
        sym_hw = Y_eq_data_all(:, k);
        decs = qammod(qamdemod(sym_hw, M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
        
        reliability = 1 ./ (abs(sym_hw - decs).^2 + 1e-6);
        W = diag(reliability / sum(reliability));
        
        inst_phase_err = angle(sym_hw .* conj(decs));
        unwrapped_phase = unwrap(inst_phase_err);
        
        A = [freq_indices, ones(length(freq_indices), 1)];
        p = (A' * W * A) \ (A' * W * unwrapped_phase);
        
        fitted_phase = p(1) * freq_indices + p(2);
        Y_eq_data_corr(:, k) = sym_hw .* exp(-1j * fitted_phase);
    end
    
    xr_hw = reshape(Y_eq_data_corr, [], 1);
    
    % --- Soft-Decision (LLR) Viterbi Kod Çözümü ---
    coded_llr_est = qamdemod(xr_hw, M_mod, 'OutputType', 'approxllr', 'UnitAveragePower', true);
    
    expected_len = 2 * (N_bits_perfram + 6);
    if length(coded_llr_est) >= expected_len
        coded_llr_est = coded_llr_est(1:expected_len);
    end
    
    decoded_bits = vitdec(coded_llr_est, params.trellis, params.tblen, 'trunc', 'unquant');
    data_est_bit_hw = decoded_bits(1:N_bits_perfram);
    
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
    
    %% HAT 2: SENTETİK AWGN DÖNGÜSÜ (SFO DÜZELTMELİ)
    sig_pwr_dB = 10*log10(mean(abs(clean_tempOFDM).^2));
    
    for i = 1:length(SNR_dB_array)
        snr_val = SNR_dB_array(i);
        noisy_OFDM = awgn(clean_tempOFDM, snr_val, sig_pwr_dB);
        noisy_Y = OFDM_demodulation(N, M, Ncp, noisy_OFDM);
        
        Y_eq_noisy_all = zeros(params.N_data_per_sym, params.N);
        for k = 1:params.N
            Y_eq_sym_n = noisy_Y(params.dataRows, k) ./ H_clean_all(:, k);
            [~, data_ind] = ismember(params.dataDataRows, params.dataRows);
            Y_eq_noisy_all(:, k) = Y_eq_sym_n(data_ind);
        end
        
        Y_eq_noisy_corr = zeros(size(Y_eq_noisy_all));
        for k = 1:params.N
            sym_n = Y_eq_noisy_all(:, k);
            decs_n = qammod(qamdemod(sym_n, M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
            
            reliability_n = 1 ./ (abs(sym_n - decs_n).^2 + 1e-6);
            W_n = diag(reliability_n / sum(reliability_n));
            
            inst_phase_n = angle(sym_n .* conj(decs_n));
            unwrapped_phase_n = unwrap(inst_phase_n);
            
            A_n = [freq_indices, ones(length(freq_indices), 1)];
            p_n = (A_n' * W_n * A_n) \ (A_n' * W_n * unwrapped_phase_n);
            
            Y_eq_noisy_corr(:, k) = sym_n .* exp(-1j * (p_n(1)*freq_indices + p_n(2)));
        end
        
        xr_noisy = reshape(Y_eq_noisy_corr, [], 1); 
        
        noisy_llr_est = qamdemod(xr_noisy, M_mod, 'OutputType', 'approxllr', 'UnitAveragePower', true);
        
        if length(noisy_llr_est) >= expected_len
            noisy_llr_est = noisy_llr_est(1:expected_len);
        end
        
        noisy_decoded_bits = vitdec(noisy_llr_est, params.trellis, params.tblen, 'trunc', 'unquant');
        noisy_bits = noisy_decoded_bits(1:N_bits_perfram);
        
        total_errs_curve(i) = total_errs_curve(i) + sum(xor(noisy_bits, data_info_bit));
    end
    ber_curve = total_errs_curve ./ (frameCount * N_bits_perfram);
    
    %% --- YÜKSEK PERFORMANSLI DİNAMİK GÜNCELLEME ---
    if isvalid(hFig)
        % Takımyıldız noktalarını güncelle (Kutu sabit kalır)
        set(hScatter, 'XData', real(xr_hw), 'YData', imag(xr_hw));
        set(hTitleConst, 'String', {'SFO Kompanzasyonlu Takımyıldız', sprintf('Metin: %s', decoded_message)});
        
        % BER eğrisini güncelle
        set(hBerPlot, 'YData', ber_curve);
        set(hTitleBer, 'String', {'BER vs SNR (SFO Düzeltme + FEC Aktif)', sprintf('Frame: %d/%d | Toplam BER: %.2e', frameCount, Target_Frames, hw_total_ber)});
        
        drawnow;
    end
end

%% Kapatma Protokolleri
final_ber = total_hw_bitErrors / total_hw_bits;
summary_str = sprintf('\n====== ANALİZ TAMAMLANDI ======\nNihai BER: %.3e\nToplam Hata: %d\n', final_ber, total_hw_bitErrors);
fprintf('%s', summary_str); fprintf(fid, '%s', summary_str); fclose(fid);

berFileID = fopen(fullfile(folderName, 'OFDM_SFO_BER_Verileri.txt'), 'w');
for i = 1:length(SNR_dB_array)
    fprintf(berFileID, '%-10d %.6e\n', SNR_dB_array(i), ber_curve(i));
end
fclose(berFileID);

drawnow; frame = getframe(hFig); imwrite(frame.cdata, fullfile(folderName, 'OFDM_SFO_Grafik.png'));
save(fullfile(folderName, 'OFDM_SFO_Results.mat'), 'SNR_dB_array', 'ber_curve', 'final_ber');
if exist('radio','var'), release(radio); end