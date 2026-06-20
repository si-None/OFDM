%% ========================================================================
%  SISO CP-OFDM Receiver - Multimedia (Dinamik Header & Hilesiz Referans)
%  ========================================================================
clear; clc; close all;

params = OFDM_define_params();

%% --- 1. Klasör ve Veri Kaydı Hazırlığı ---
timestamp = datestr(now, 'dd.mm.yyyy_HH.MM');
save_dir = fullfile('Received_Data', timestamp);
if ~exist(save_dir, 'dir'), mkdir(save_dir); end

fprintf('====== OFDM MULTİMEDYA SİSTEMİ BAŞLADI ======\n');
fprintf('Kayıt Klasörü: %s\n\n', save_dir);

%% --- 2. Ground Truth (Kusursuz Referanslar) ---
% [HİLESİZ MOD] TX tarafındaki metnin BİREBİR aynısı olmalı!
expected_txt_msg = 'OFDM MULTIMEDIA'; 
txt_bin = de2bi(int8(expected_txt_msg), 8, 'left-msb');
expected_txt_base = reshape(txt_bin.', [], 1);

try
    gt_img = imread('resim7.jpg'); % TX'teki resimle birebir aynı olmalı
    gt_img = imresize(gt_img, params.img_size);
    if size(gt_img, 3) == 1, gt_img = cat(3, gt_img, gt_img, gt_img); end
    gt_bin = de2bi(gt_img(:), 8, 'left-msb'); 
    full_img_bitstream = reshape(gt_bin.', [], 1); 
    
    total_needed_bits = params.total_img_frames * params.payload_bits;
    if length(full_img_bitstream) < total_needed_bits
        full_img_bitstream = [full_img_bitstream; zeros(total_needed_bits - length(full_img_bitstream), 1)];
    end
catch
    warning('Referans resim bulunamadı! Hata oranları yanlış çıkabilir.');
end

%% --- 3. Analiz Değişkenleri ---
Target_Frames = 2000;
perf_frame_counter = 0;
snr_range = 0:5:40; 
total_errors = zeros(size(snr_range));
total_bits_count = 0;
ber_results = zeros(size(snr_range));

img_buffer = zeros(params.total_img_frames * params.payload_bits, 1); 
received_img_frames = []; 

global_hw_errors = 0;
global_hw_bits   = 0;
rx_chars_final   = 'Mesaj alinmadi';

%% --- 4. SDRu Kurulumu ---
connectedRadios = findsdru;
if ~isempty(connectedRadios) && ~isempty(connectedRadios(1).Platform)
    rxPlat = connectedRadios(1).Platform; rxSerial = connectedRadios(1).SerialNum;
else
    rxPlat = 'B200'; rxSerial = '31C47B7'; 
end

radio = comm.SDRuReceiver('Platform', rxPlat, 'SerialNum', rxSerial, ...
    'MasterClockRate', params.MasterClockRate, 'CenterFrequency', params.rfTxFreq, ...
    'Gain', params.RxGain, 'DecimationFactor', params.MasterClockRate / params.Fs, ...
    'SamplesPerFrame', 4 * params.unitFrame, 'OutputDataType', 'double');
radio.EnableBurstMode = true; radio.NumFramesInBurst = 1;

hFig = figure('Name', 'OFDM Multimedia Monitor', 'Position', [50 100 1500 500], 'Color', 'k');
set(hFig, 'InvertHardcopy', 'off'); 

%% --- 5. Ana Alıcı Döngüsü ---
while true
    [rxSig, len, ~] = radio();
    if len <= 0, continue; end
    
    % Senkronizasyon 
    sigRMS = sqrt(mean(abs(rxSig).^2));
    mfOut = abs(conv(rxSig, params.matchedFilter));
    [maxMF, bestPeak] = max(mfOut(1:length(rxSig)));
    if maxMF < 0.40 * sigRMS * params.pLen, continue; end
    
    preambleStart = bestPeak - params.pLen + 1;
    if preambleStart < 1 || bestPeak > length(rxSig), continue; end
    
    rxPreamble = rxSig(preambleStart:bestPeak);
    phaseDiff  = angle(sum(rxPreamble(params.halfLen+1:2*params.halfLen) .* conj(params.preamble_h2)) * ...
                 conj(sum(rxPreamble(1:params.halfLen) .* conj(params.preamble_h1))));
    cfo_est    = phaseDiff * params.Fs / (2 * pi * params.halfLen);
    t_vec      = (0:length(rxSig)-1).' / params.Fs;
    rxSig_corr = rxSig .* exp(-1j * 2 * pi * cfo_est * t_vec);
    
    best_offset = 0; best_h = 0;
    for offset = -3:3
        frameStart = bestPeak + params.Nzp + 1 + offset;
        if frameStart + params.ofdmLen - 1 > length(rxSig_corr), continue; end
        temp_Y = OFDM_demodulation(params.N, params.M, params.Ncp, rxSig_corr(frameStart : frameStart + params.ofdmLen - 1));
        p_energy = mean(abs(temp_Y(params.dataRows, params.np)));
        if p_energy > best_h, best_h = p_energy; best_offset = offset; end
    end
    if best_h == 0, continue; end
    
    frameStart = bestPeak + params.Nzp + 1 + best_offset;
    clean_tempOFDM = rxSig_corr(frameStart : frameStart + params.ofdmLen - 1);

    %% --- Demodülasyon ve Phase Tracking ---
    clean_Y = OFDM_demodulation(params.N, params.M, params.Ncp, clean_tempOFDM);
    H_est_hw = clean_Y(params.dataRows, params.np) / (params.pilotValue/sqrt(params.Md));
    Y_eq_hw = clean_Y(params.dataRows, params.dataSymCols) ./ H_est_hw;
    
    for col = 1:size(Y_eq_hw, 2)
        sym_hw = Y_eq_hw(:, col);
        decs = qammod(qamdemod(sym_hw, params.M_mod, 'UnitAveragePower', true), params.M_mod, 'UnitAveragePower', true);
        phase_err = angle(mean(sym_hw .* conj(decs)));
        Y_eq_hw(:, col) = sym_hw .* exp(-1j * phase_err);
    end

    data_bits = qamdemod(Y_eq_hw(:), params.M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
    
    header_bits  = data_bits(1:params.header_bits);
    payload_type = bi2de(header_bits(1:8)', 'left-msb');
    rx_frame_id  = bi2de(header_bits(9:24)', 'left-msb');
    payload_bits = data_bits(params.header_bits+1:end);
    
    is_valid_payload = false; 
    
    if payload_type == 0 
        % METİN İŞLEME
        L_chars = rx_frame_id; 
        
        if L_chars > 0 && (L_chars * 8) <= params.payload_bits
            payload_end = L_chars * 8;
            rx_matrix = reshape(payload_bits(1:payload_end), 8, []).';
            rx_chars_final = char(bi2de(rx_matrix, 'left-msb')).';
        else
            payload_end = 0;
            rx_chars_final = 'BOS/HATALI METIN';
        end
        
        % --- HİLESİZ, KATIKSIZ GROUND TRUTH (GT) OLUŞTURMA ---
        % 1. Tamamı sıfır olan 2968 bitlik referans iskeleti oluştur
        payload_gt = zeros(params.payload_bits, 1);
        
        % 2. Orijinal Metin Bitlerini Yerleştir (Körlük İptal Edildi)
        min_len = min(length(expected_txt_base), params.payload_bits);
        payload_gt(1:min_len) = expected_txt_base(1:min_len);
        
        % 3. Paketin geri kalanını PRBS (Test Dizisi) ile doldur
        rng(1911); 
        bits_remaining = params.payload_bits - length(expected_txt_base);
        if bits_remaining > 0
            expected_prbs = randi([0 1], bits_remaining, 1);
            payload_gt(min_len + 1 : end) = expected_prbs; 
        end
        
        is_valid_payload = true;
        
    elseif payload_type == 1 && rx_frame_id > 0 && rx_frame_id <= params.total_img_frames
        % RESİM İŞLEME
        start_idx = (rx_frame_id - 1) * params.payload_bits + 1;
        end_idx   = rx_frame_id * params.payload_bits;
        
        img_buffer(start_idx:end_idx) = payload_bits;
        if ~ismember(rx_frame_id, received_img_frames)
            received_img_frames = [received_img_frames, rx_frame_id]; 
        end
        payload_gt = full_img_bitstream(start_idx:end_idx); 
        is_valid_payload = true;
    end

    %% --- Hata Analizi ve Konsol Çıktısı ---
    if is_valid_payload
        perf_frame_counter = perf_frame_counter + 1;
        
        % Anlık Donanım BER Ölçümü 
        hw_frame_errs = sum(payload_gt ~= payload_bits);
        hw_frame_ber  = hw_frame_errs / params.payload_bits;
        global_hw_errors = global_hw_errors + hw_frame_errs;
        global_hw_bits   = global_hw_bits + params.payload_bits;
        
        if payload_type == 0
            fprintf('Frame BER: %.2e | CFO: %5.1f Hz | Mesaj: %s\n', ...
                     hw_frame_ber, cfo_est, rx_chars_final);
        end

        % Sanal SNR Süpürmesi 
        for s_idx = 1:length(snr_range)
            rx_noisy = awgn(clean_tempOFDM, snr_range(s_idx), 'measured');
            Y_noisy = OFDM_demodulation(params.N, params.M, params.Ncp, rx_noisy);
            H_noisy = Y_noisy(params.dataRows, params.np) / (params.pilotValue/sqrt(params.Md));
            Y_eq_noisy = Y_noisy(params.dataRows, params.dataSymCols) ./ H_noisy;
            
            for col = 1:size(Y_eq_noisy, 2)
                sym_n = Y_eq_noisy(:, col);
                decs_n = qammod(qamdemod(sym_n, params.M_mod, 'UnitAveragePower', true), params.M_mod, 'UnitAveragePower', true);
                phase_err_n = angle(mean(sym_n .* conj(decs_n)));
                Y_eq_noisy(:, col) = sym_n .* exp(-1j * phase_err_n);
            end
            bits_noisy = qamdemod(Y_eq_noisy(:), params.M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
            total_errors(s_idx) = total_errors(s_idx) + sum(payload_gt ~= bits_noisy(params.header_bits+1:end));
        end
        total_bits_count = total_bits_count + params.payload_bits;
        ber_results = total_errors / total_bits_count;
    end

    %% --- Görselleştirme ---
    if isvalid(hFig) && ~isempty(received_img_frames)
        subplot(1,3,1);
        plot(Y_eq_hw(:), 'y.', 'MarkerSize', 6); hold on; grid on; axis([-2 2 -2 2]); axis equal;
        title('Takimyildizi (Phase Tracked)', 'Color', 'w'); set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w'); hold off;

        subplot(1,3,2);
        semilogy(snr_range, ber_results, 'y-s', 'LineWidth', 2, 'MarkerFaceColor', 'r');
        grid on; ylim([1e-5 1]); xlim([0 40]);
        title(sprintf('BER vs SNR (%d/%d)', perf_frame_counter,Target_Frames), 'Color', 'w');
        xlabel('SNR (dB)'); ylabel('BER'); set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w');

        subplot(1,3,3);
        rx_matrix = reshape(img_buffer(1:params.total_img_bits), 8, []).';
        rx_img_data = reshape(uint8(bi2de(rx_matrix, 'left-msb')), [params.img_size, params.img_channels]);
        imshow(rx_img_data);
        title(sprintf('Goruntu: %d / %d Paket', length(received_img_frames), params.total_img_frames), 'Color', 'w');
        drawnow;
    end

    %% --- Dinamik Durdurma ve Nihai Kayıt ---
    if (perf_frame_counter >= Target_Frames) && (length(received_img_frames) >= params.total_img_frames)
        fprintf('\n====== ANALİZ TAMAMLANDI. KAYITLAR YAPILIYOR... ======\n');
        
        final_hw_ber = global_hw_errors / global_hw_bits;
        
        report_path = fullfile(save_dir, 'Simulation_Report.txt');
        fid = fopen(report_path, 'w');
        fprintf(fid, '====== OFDM SİSTEM PERFORMANS RAPORU ======\n');
        fprintf(fid, 'Tarih/Saat: %s\n', timestamp);
        fprintf(fid, 'Toplam Analiz Edilen Frame: %d\n', perf_frame_counter);
        fprintf(fid, 'Toplam İletilen Bit (Donanım): %d\n', global_hw_bits);
        fprintf(fid, 'Toplam Hatalı Bit (Donanım)   : %d\n', global_hw_errors);
        fprintf(fid, 'Ortalama BER         : %.2e\n', final_hw_ber);
        fprintf(fid, '\nSNR (dB) | BER (Sanal AWGN)\n%s\n', repmat('-', 1, 25));
        for i = 1:length(snr_range)
            fprintf(fid, '%7d | %.2e\n', snr_range(i), ber_results(i));
        end
        fprintf(fid, '\nSon Alinan Mesaj: %s\n', rx_chars_final);
        fclose(fid);
        
        save(fullfile(save_dir, 'Simulation_Data.mat'), 'snr_range', 'ber_results', 'global_hw_errors', 'global_hw_bits', 'final_hw_ber');
        
        imwrite(rx_img_data, fullfile(save_dir, 'Received_Image.png'));
        saveas(hFig, fullfile(save_dir, 'Performance_Dashboard.png'));
        
        fprintf('Tüm veriler kaydedildi: %s\n', save_dir);
        break; 
    end
end