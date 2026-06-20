%% ========================================================================
%  SISO CP-OFDM Receiver - Multimedia 
%  (Dinamik Header + FEC + Lineer MMSE + Kenarı Çivilenmiş Pilot)
%  =======================================================================
clear; clc; close all;

params = OFDM_define_params();

%% --- 1. Klasör ve Veri Kaydı Hazırlığı ---
timestamp = datestr(now, 'dd.mm.yyyy_HH.MM');
save_dir = fullfile('Received_Data', timestamp);
if ~exist(save_dir, 'dir'), mkdir(save_dir); end

fprintf('====== OFDM MULTİMEDYA SİSTEMİ BAŞLADI ======\n');
fprintf('Kayıt Klasörü: %s\n\n', save_dir);

%% --- 2. Ground Truth (Kusursuz Referanslar) ---
expected_txt_msg = 'OFDM MULTIMEDIA'; 
txt_bin = de2bi(int8(expected_txt_msg), 8, 'left-msb');
expected_txt_base = reshape(txt_bin.', [], 1);

try
    gt_img = imread('resim7.jpg'); 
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
Target_Frames = 20000;
perf_frame_counter = 0;
snr_range = 0:5:35; 
total_errors = zeros(size(snr_range));
total_bits_count = 0;
ber_results = zeros(size(snr_range));

img_buffer = zeros(params.total_img_frames * params.payload_bits, 1); 
received_img_frames = []; 

global_hw_errors = 0;
global_hw_bits   = 0;
rx_chars_final   = 'Mesaj alinmadi';

all_rx_messages  = {}; 

%% --- 4. SDRu Kurulumu ---
rxPlat   = 'B200';      
rxSerial = '31C9574';   

radio = comm.SDRuReceiver('Platform', rxPlat, 'SerialNum', rxSerial, ...
    'MasterClockRate', params.MasterClockRate, 'CenterFrequency', params.rfTxFreq, ...
    'Gain', params.RxGain, 'DecimationFactor', params.MasterClockRate / params.Fs, ...
    'SamplesPerFrame', 4 * params.unitFrame, 'OutputDataType', 'double');
radio.EnableBurstMode = true; radio.NumFramesInBurst = 1;

%% Arayüz Grafik Objelerinin İlklendirilmesi ---
hFig = figure('Name', 'SISO CP-OFDM Real-Time Monitor Dashboard', 'Position', [50 100 1550 520], 'Color', [0.06 0.06 0.06]);
set(hFig, 'InvertHardcopy', 'off'); 

subplot(1,3,1);
ideal_pts = qammod(0:params.M_mod-1, params.M_mod, 'UnitAveragePower', true);
plot(real(ideal_pts), imag(ideal_pts), 'o', 'MarkerSize', 16, 'MarkerFaceColor', [1 0.9 0], 'MarkerEdgeColor', 'k', 'LineWidth', 2); 
hold on; grid on;

hConstPlot = plot(NaN, NaN, 'r.', 'MarkerSize', 6); 

xlim([-2 2]); ylim([-2 2]); 
axis square; 
set(gca, 'XLimMode', 'manual', 'YLimMode', 'manual', 'ZLimMode', 'manual', ...
         'DataAspectRatioMode', 'manual', 'PlotBoxAspectRatioMode', 'manual', ...
         'Color', [0.11 0.11 0.11], 'XColor', 'w', 'YColor', 'w', ...
         'GridColor', [0.35 0.35 0.35], 'GridAlpha', 0.6);

title('Takımyıldızı Diyagramı (Phase Tracked)', 'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('In-Phase (I)', 'Color', [0.8 0.8 0.8]); ylabel('Quadrature (Q)', 'Color', [0.8 0.8 0.8]);

subplot(1,3,2);
hBerPlot = semilogy(snr_range, zeros(size(snr_range)), 'b-s', 'LineWidth', 2, 'MarkerFaceColor', 'b', 'MarkerSize', 5);
grid on; ylim([1e-5 1]); xlim([0 35]);
title('BER vs SNR Performansı', 'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
xlabel('SNR (dB)', 'Color', [0.8 0.8 0.8]); ylabel('Bit Error Rate (BER)', 'Color', [0.8 0.8 0.8]);
set(gca, 'Color', [0.11 0.11 0.11], 'XColor', 'w', 'YColor', 'w', 'GridColor', [0.35 0.35 0.35], 'GridAlpha', 0.6);

subplot(1,3,3);
hImgPlot = imshow(uint8(zeros([params.img_size, params.img_channels])));
title('Alınan Multimedya Görseli', 'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
set(gca, 'XColor', [0.2 0.2 0.2], 'YColor', [0.2 0.2 0.2]);

%% --- 5. Ana Alıcı Döngüsü ---
while true
    [rxSig, len, ~] = radio();
    if len <= 0, continue; end
    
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
        
        p_energy = mean(mean(abs(temp_Y(params.dataRows(params.pilotIdx), :))));
        if p_energy > best_h, best_h = p_energy; best_offset = offset; end
    end
    if best_h == 0, continue; end
    
    frameStart = bestPeak + params.Nzp + 1 + best_offset;
    clean_tempOFDM = rxSig_corr(frameStart : frameStart + params.ofdmLen - 1);

    %% --- Demodülasyon ve GERÇEK MMSE Kestirimi ---
    clean_Y = OFDM_demodulation(params.N, params.M, params.Ncp, clean_tempOFDM);
    Y_data_region = clean_Y(params.dataRows, :);
    
    % 1. Guard Band üzerinden gerçek zamanlı HW Gürültü Varyansının (N0) Ölçümü
    noise_var_hw = var(clean_Y(params.guardRows(:)));
    if noise_var_hw == 0 || isnan(noise_var_hw), noise_var_hw = 1e-6; end 
    
    % 2. Pilotların Çekilmesi ve LS Kestirimi
    Y_pilots = Y_data_region(params.pilotIdx, :);
    H_ls_pilots = Y_pilots / (params.pilotValue / sqrt(params.numDataSubcarriers));
    
    % 3. Frekans Domeninde Güvenli Lineer İnterpolasyon (Extrapolasyon YOK)
    H_est_hw = zeros(params.Md, params.N);
    for col = 1:params.N
        H_est_hw(:, col) = interp1(params.pilotIdx, H_ls_pilots(:, col), 1:params.Md, 'linear');
    end
    
    % 4. MMSE Eşitleme (Gürültü Büyütme Zafiyetini Kapatıyoruz)
    W_mmse_hw = conj(H_est_hw) ./ (abs(H_est_hw).^2 + noise_var_hw);
    Y_eq_full = Y_data_region .* W_mmse_hw;
    
    % Sadece Verileri Çek
    Y_eq_hw = Y_eq_full(params.dataIdx, :); 
    
    % 5. Eski Sistemdeki Klasik Phase Tracking
    for col = 1:size(Y_eq_hw, 2)
        sym_hw = Y_eq_hw(:, col);
        decs = qammod(qamdemod(sym_hw, params.M_mod, 'UnitAveragePower', true), params.M_mod, 'UnitAveragePower', true);
        phase_err = angle(mean(sym_hw .* conj(decs)));
        Y_eq_hw(:, col) = sym_hw .* exp(-1j * phase_err);
    end

    % Soft-Decision LLR Çıkarımı ve Viterbi Decoder
    llr_hw = qamdemod(Y_eq_hw(:), params.M_mod, 'OutputType', 'approxllr', 'UnitAveragePower', true);
    data_bits = vitdec(llr_hw, params.trellis, params.tblen, 'trunc', 'unquant');
    
    header_bits  = data_bits(1:params.header_bits);
    payload_type = bi2de(header_bits(1:8)', 'left-msb');
    rx_frame_id  = bi2de(header_bits(9:24)', 'left-msb');
    payload_bits = data_bits(params.header_bits+1:end);
    
    is_valid_payload = false; 
    
    if payload_type == 0 
        L_chars = rx_frame_id; 
        
        if L_chars > 0 && (L_chars * 8) <= params.payload_bits
            payload_end = L_chars * 8;
            rx_matrix = reshape(payload_bits(1:payload_end), 8, []).';
            rx_chars_final = char(bi2de(rx_matrix, 'left-msb')).';
        else
            payload_end = 0;
            rx_chars_final = 'BOS/HATALI METIN';
        end
        
        all_rx_messages{end+1} = rx_chars_final; 
        
        payload_gt = zeros(params.payload_bits, 1);
        min_len = min(length(expected_txt_base), params.payload_bits);
        payload_gt(1:min_len) = expected_txt_base(1:min_len);
        
        rng(1911); 
        bits_remaining = params.payload_bits - length(expected_txt_base);
        if bits_remaining > 0
            expected_prbs = randi([0 1], bits_remaining, 1);
            payload_gt(min_len + 1 : end) = expected_prbs; 
        end
        
        is_valid_payload = true;
        
    elseif payload_type == 1 && rx_frame_id > 0 && rx_frame_id <= params.total_img_frames
        start_idx = (rx_frame_id - 1) * params.payload_bits + 1;
        end_idx   = rx_frame_id * params.payload_bits;
        
        img_buffer(start_idx:end_idx) = payload_bits;
        if ~ismember(rx_frame_id, received_img_frames)
            received_img_frames = [received_img_frames, rx_frame_id]; 
        end
        payload_gt = full_img_bitstream(start_idx:end_idx); 
        is_valid_payload = true;
    end

    %% --- Hata Analizi ---
    if is_valid_payload
        perf_frame_counter = perf_frame_counter + 1;
        
        hw_frame_errs = sum(payload_gt ~= payload_bits);
        hw_frame_ber  = hw_frame_errs / params.payload_bits;
        global_hw_errors = global_hw_errors + hw_frame_errs;
        global_hw_bits   = global_hw_bits + params.payload_bits;
        
        if payload_type == 0
            fprintf('Frame BER: %.2e | CFO: %5.1f Hz | Mesaj: %s\n', ...
                     hw_frame_ber, cfo_est, rx_chars_final);
        end

        % Sanal SNR Sweep - MMSE Entegrasyonu
        for s_idx = 1:length(snr_range)
            rx_noisy = awgn(clean_tempOFDM, snr_range(s_idx), 'measured');
            Y_noisy = OFDM_demodulation(params.N, params.M, params.Ncp, rx_noisy);
            
            % Sanal sweep için teorik gürültü varyansı
            snr_linear = 10^(snr_range(s_idx)/10);
            noise_var_virtual = 1 / snr_linear;
            
            Y_noisy_data = Y_noisy(params.dataRows, :);
            Y_noisy_pilots = Y_noisy_data(params.pilotIdx, :);
            H_ls_noisy = Y_noisy_pilots / (params.pilotValue / sqrt(params.numDataSubcarriers));
            
            H_est_noisy = zeros(params.Md, params.N);
            for col = 1:params.N
                H_est_noisy(:, col) = interp1(params.pilotIdx, H_ls_noisy(:, col), 1:params.Md, 'linear');
            end
            
            % Sanal Kanal için MMSE Uygulaması
            W_mmse_noisy = conj(H_est_noisy) ./ (abs(H_est_noisy).^2 + noise_var_virtual);
            Y_eq_noisy_full = Y_noisy_data .* W_mmse_noisy;
            Y_eq_noisy = Y_eq_noisy_full(params.dataIdx, :);
            
            for col = 1:size(Y_eq_noisy, 2)
                sym_n = Y_eq_noisy(:, col);
                decs_n = qammod(qamdemod(sym_n, params.M_mod, 'UnitAveragePower', true), params.M_mod, 'UnitAveragePower', true);
                phase_err_n = angle(mean(sym_n .* conj(decs_n)));
                Y_eq_noisy(:, col) = sym_n .* exp(-1j * phase_err_n);
            end
            
            llr_noisy = qamdemod(Y_eq_noisy(:), params.M_mod, 'OutputType', 'approxllr', 'UnitAveragePower', true);
            bits_noisy = vitdec(llr_noisy, params.trellis, params.tblen, 'trunc', 'unquant');
            
            total_errors(s_idx) = total_errors(s_idx) + sum(payload_gt ~= bits_noisy(params.header_bits+1:end));
        end
        total_bits_count = total_bits_count + params.payload_bits;
        ber_results = total_errors / total_bits_count;
    end

    %% --- Akıllı Görselleştirme Döngüsü ---
    if mod(perf_frame_counter, 10) == 0
        if isvalid(hFig) && ~isempty(received_img_frames)
            
            set(hConstPlot, 'XData', real(Y_eq_hw(:)), 'YData', imag(Y_eq_hw(:)));
            
            set(hBerPlot, 'YData', ber_results);
            title(subplot(1,3,2), sprintf('BER vs SNR (%d/%d)', perf_frame_counter, Target_Frames), 'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
            
            rx_matrix = reshape(img_buffer(1:params.total_img_bits), 8, []).';
            rx_img_data = reshape(uint8(bi2de(rx_matrix, 'left-msb')), [params.img_size, params.img_channels]);
            set(hImgPlot, 'CData', rx_img_data);
            title(subplot(1,3,3), sprintf('Görüntü: %d / %d Paket', length(received_img_frames), params.total_img_frames), 'Color', 'w', 'FontSize', 12, 'FontWeight', 'bold');
            
            drawnow;
        end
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
        
        text_path = fullfile(save_dir, 'Received_Text.txt');
        fid_txt = fopen(text_path, 'w');
        for idx_txt = 1:length(all_rx_messages)
            fprintf(fid_txt, '%s\n', all_rx_messages{idx_txt});
        end
        fclose(fid_txt);
        
        save(fullfile(save_dir, 'Simulation_Data.mat'), 'snr_range', 'ber_results', 'global_hw_errors', 'global_hw_bits', 'final_hw_ber');
        imwrite(rx_img_data, fullfile(save_dir, 'Received_Image.png'));
        saveas(hFig, fullfile(save_dir, 'Performance_Dashboard.png'));
        
        fprintf('Tüm veriler kaydedildi: %s\n', save_dir);
        break; 
    end
end