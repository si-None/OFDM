%% ========================================================================
%  SISO CP-OFDM Receiver - DEBUG & PERFORMANCE VERSION
%  ========================================================================
clear; clc; close all;

% --- 1.KLASÖR OLUŞTURMA ---
zamanDamgasi = datestr(now, 'yyyy_mm_dd_HH_MM_SS'); 
folderName = sprintf('OFDM_Sonuclar_%s', zamanDamgasi);

if ~exist(folderName, 'dir')
    mkdir(folderName);
end
fprintf('Simülasyon çıktıları şu klasöre kaydedilecek: %s\n', folderName);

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
    rxPlat = connectedRadios(1).Platform; rxSerial = connectedRadios(1).SerialNum;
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

Target_Frames = 1000;
frameCount    = 0;
snr_vec_dB            = 0:5:40;
total_bit_errors_awgn = zeros(size(snr_vec_dB));
total_bits_awgn       = 0;

%% --- FİGÜR OLUŞTURMA ---
hFig = figure('Name', 'OFDM Performans Analizi', ...
              'Position', [100 100 1200 500], ...
              'Color', [0.15 0.15 0.15]); 

fprintf('\n====== OFDM Veri Toplama Başlıyor ======\n');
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
    best_offset = 0; 
    best_h = 0;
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
    
    %% --- BÖLÜM A: DONANIM EŞİTLEME VE FAZ İZLEME ---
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
    hw_inst_BER     = sum(xor(data_est_bit_hw, data_info_bit)) / N_bits_perfram;
    frameCount      = frameCount + 1;
    
    %% --- BÖLÜM B: AWGN DÖNGÜSÜ ---
    sigPower = mean(abs(Y_data_hw(:)).^2);
    for snr_idx = 1:length(snr_vec_dB)
        snr_lin = 10^(snr_vec_dB(snr_idx)/10);
        noise_var = sigPower / snr_lin; 
        noise_data = sqrt(noise_var/2) * (randn(size(Y_data_hw)) + 1j*randn(size(Y_data_hw)));
        noise_pilot = sqrt(noise_var/2) * (randn(size(H_est_hw)) + 1j*randn(size(H_est_hw)));
        noisy_Y_data = Y_data_hw + noise_data;
        noisy_Y_pilot = clean_Y(params.dataRows, params.np) + noise_pilot;
        
        H_est_n  = noisy_Y_pilot / tx_pilot_norm;
        Y_eq_n   = noisy_Y_data ./ H_est_n;
        
        Y_eq_n_corr = zeros(size(Y_eq_n));
        for col = 1:size(Y_eq_n, 2)
            sym_n = Y_eq_n(:, col);
            decs = qammod(qamdemod(sym_n, M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
            p_err = angle(mean(sym_n .* conj(decs)));
            Y_eq_n_corr(:, col) = sym_n .* exp(-1j * p_err);
        end
        xr_n = reshape(Y_eq_n_corr, [], 1);
        data_est_n = qamdemod(xr_n, M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
        total_bit_errors_awgn(snr_idx) = total_bit_errors_awgn(snr_idx) + sum(xor(data_est_n, data_info_bit));
    end
    total_bits_awgn   = total_bits_awgn + N_bits_perfram;
    current_ber_curve = total_bit_errors_awgn / total_bits_awgn;
    current_ber_curve(current_ber_curve == 0) = 1e-6;
    
    % Konsol Çıktısı
    fprintf('[Frame %03d/%03d] | FRAME BER: %.3e | TOPLAM BER: %.3e\n', ...
            frameCount, Target_Frames, hw_inst_BER, current_ber_curve(end));
    
    %% --- BÖLÜM C: GÖRSELLEŞTİRME ---
    if isvalid(hFig)
        % 1. Grafik: Constellation
        ax1 = subplot(1,2,1);
        plot(xr_hw,'r.'); 
        hold on;
        ref = qammod((0:M_mod-1)', M_mod, 'UnitAveragePower', true);
        plot(ref,'ko','LineWidth',2); hold off;
        
        t1 = title(sprintf('Donanım Constellation\nAnlık BER: %.2e', hw_inst_BER));
        set(t1, 'Color', 'w', 'FontWeight', 'bold');
        grid on; 
        axis([-2 2 -2 2]); 
        axis equal;
        set(ax1, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', 'GridColor', 'w');

        % 2. Grafik: BER-SNR Eğrisi
        ax2 = subplot(1,2,2);
        semilogy(snr_vec_dB, current_ber_curve, '-bo', 'LineWidth', 2, 'MarkerFaceColor', 'b');
        grid on;
        
        t2 = title(sprintf('BER - SNR Eğrisi\nToplanan Frame: %d/%d', frameCount, Target_Frames));
        set(t2, 'Color', 'w', 'FontWeight', 'bold');
        
        xl = xlabel('SNR (dB)');
        set(xl, 'Color', 'w');
        yl = ylabel('BER'); 
        set(yl, 'Color', 'w');
        
        ylim([1e-6 1]); xlim([0 40]); 
        set(ax2, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w', ...
                 'GridColor', 'w', 'MinorGridColor', 'w');
        
        drawnow limitrate;
    end
end
fprintf('\n====== VERİ TOPLAMA BİTTİ ======\n');
if exist('radio','var'), release(radio); end

%% --- SİMÜLASYON ÖZETİ YAZDIRMA ---
fprintf('\n================ SİMÜLASYON ÖZETİ ================\n');
fprintf('Gönderilen Toplam Çerçeve (Frame)  : %d\n', Target_Frames);
fprintf('Her SNR için Toplam İşlenen Bit    : %d\n', total_bits_awgn);
fprintf('----------------------------------------\n');
fprintf(' SNR (dB) |      Toplam BER \n');
fprintf('----------------------------------------\n');
for i = 1:length(snr_vec_dB)
    fprintf('   %2d     |      %.4e\n', snr_vec_dB(i), current_ber_curve(i));
end
fprintf('========================================\n');

%% --- SİMÜLASYON KLASÖRÜNE KAYDETME İŞLEMİ ---
if isvalid(hFig)
    fprintf('\n====== DOSYALAR KLASÖRE KAYDEDİLİYOR ======\n');
    
    drawnow;
    pause(0.5); 
    
    % 1. .png Kaydı 
    pngPath = fullfile(folderName, 'OFDM_BER_Grafik.png');
    frame = getframe(hFig);
    imwrite(frame.cdata, pngPath);
    
    % 2. .fig Kaydı 
    figPath = fullfile(folderName, 'OFDM_BER_Grafik.fig');
    savefig(hFig, figPath);
    
    % 3. .mat Kaydı (Ham veriyi saklaması için değişken bırakıldı)
    matPath = fullfile(folderName, 'OFDM_BER_Verileri.mat');
    ber_snr_egrisi = current_ber_curve;
    snr_degerleri = snr_vec_dB;
    save(matPath, 'snr_degerleri', 'ber_snr_egrisi', 'xr_hw', 'total_bits_awgn');
    
    % 4. .txt Kaydı (Sadeleştirilmiş haliyle)
    txtPath = fullfile(folderName, 'OFDM_BER_Verileri.txt');
    fileID = fopen(txtPath, 'w');
    fprintf(fileID, 'OFDM BER Performans Sonuclari\n');
    fprintf(fileID, 'Klasor: %s\n', folderName);
    fprintf(fileID, 'Tarih : %s\n', datestr(now));
    fprintf(fileID, '---------------------------------\n');
    fprintf(fileID, 'Gonderilen Toplam Bit: %d\n\n', total_bits_awgn);
    fprintf(fileID, 'SNR (dB)\tBER\n');
    fprintf(fileID, '--------\t---\n');
    for i = 1:length(snr_degerleri)
        fprintf(fileID, '%d\t\t%e\n', snr_degerleri(i), ber_snr_egrisi(i));
    end
    fclose(fileID);
    
    fprintf('Tüm dosyalar başarıyla %s klasörüne kaydedildi.\n', folderName);
end