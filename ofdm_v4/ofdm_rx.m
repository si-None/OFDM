%% ========================================================================
%  SISO CP-OFDM Receiver - Final Version: Monitoring & Data Logging
%  =======================================================================
clear; clc; close all;

params         = OFDM_define_params();
N              = params.N;
M              = params.M;
Ncp            = params.Ncp;
pilotValue     = params.pilotValue;
M_mod          = params.M_mod;
rfTxFreq       = params.rfTxFreq;
Fs             = params.Fs;
MasterClockRate = params.MasterClockRate;
ofdmLen        = params.ofdmLen;
unitFrame      = params.unitFrame;

pLen          = length(params.preamble);
matchedFilter = params.matchedFilter;
halfLen       = floor(pLen / 2);
preamble_h1   = params.preamble(1 : halfLen);
preamble_h2   = params.preamble(halfLen + 1 : 2 * halfLen);

%% --- 1. Klasör ve Dosya Yapılandırması ---
main_folder = 'Received_Data';
if ~exist(main_folder, 'dir'), mkdir(main_folder); end

% Her simülasyon için özel zaman damgalı klasör
sim_id = datestr(now, 'yyyymmdd_HHMMSS');
sim_folder = fullfile(main_folder, sim_id);
mkdir(sim_folder);

%% --- 2. Mutlak Referans (Ground Truth) Hazırlığı ---
try
    % Gönderilen resim dosyasının adını buradan kontrol edebilirsin
    gt_img = imread('resim4.jpeg'); 
    gt_img = imresize(gt_img, [256, 256]);
    if size(gt_img, 3) == 1, gt_img = cat(3, gt_img, gt_img, gt_img); end
    gt_bin = de2bi(gt_img(:), 8, 'left-msb'); 
    full_tx_bitstream = reshape(gt_bin.', [], 1); 
    fprintf('Referans yüklendi. Klasör oluşturuldu: %s\n', sim_id);
catch
    warning('Referans resim bulunamadı! BER sonuçları hatalı çıkacaktır.');
    full_tx_bitstream = zeros(256*256*3*8, 1);
end

%% --- 3. Performans Analizi Değişkenleri ---
target_perf_frames = 2000; 
snr_range          = 0:5:40; 
total_errors       = zeros(size(snr_range));
total_bits_count   = 0;
ber_results        = zeros(size(snr_range));
perf_frame_counter = 0; 

%% SDRu Kurulumu
connectedRadios = findsdru;
if ~isempty(connectedRadios) && ~isempty(connectedRadios(1).Platform)
    rxPlat = connectedRadios(1).Platform; rxSerial = connectedRadios(1).SerialNum;
else
    rxPlat = 'B200'; rxSerial = '31C47B7'; 
end

radio = comm.SDRuReceiver('Platform', rxPlat, 'SerialNum', rxSerial, ...
    'MasterClockRate', MasterClockRate, 'CenterFrequency', rfTxFreq, ...
    'Gain', params.RxGain, 'DecimationFactor', MasterClockRate / Fs, ...
    'SamplesPerFrame', 4 * unitFrame, 'OutputDataType', 'double');
radio.EnableBurstMode = true; radio.NumFramesInBurst = 1;

%% Değişkenler ve Buffer
img_size = [256, 256]; num_channels = 3; 
total_img_bits = prod(img_size) * num_channels * 8; 
img_buffer = zeros(ceil(total_img_bits/params.payload_bits)*params.payload_bits, 1); 
received_frames_log = []; 

hFig = figure('Name', 'OFDM RX: Final Monitoring Station', 'Position', [50 100 1500 500], 'Color', 'k');
set(hFig, 'InvertHardcopy', 'off'); 

while true
    [rxSig, len, ~] = radio();
    if len <= 0, continue; end
    
    % --- Senkronizasyon (Preamble & CFO) ---
    sigRMS = sqrt(mean(abs(rxSig).^2));
    mfOut = abs(conv(rxSig, matchedFilter));
    [maxMF, bestPeak] = max(mfOut(1:length(rxSig)));
    if maxMF < 0.40 * sigRMS * pLen, continue; end
    
    preambleStart = bestPeak - pLen + 1;
    if preambleStart < 1 || bestPeak > length(rxSig), continue; end
    
    rxPreamble = rxSig(preambleStart:bestPeak);
    phaseDiff  = angle(sum(rxPreamble(halfLen+1:2*halfLen) .* conj(preamble_h2)) * ...
                 conj(sum(rxPreamble(1:halfLen) .* conj(preamble_h1))));
    cfo_est    = phaseDiff * Fs / (2 * pi * halfLen);
    t_vec      = (0:length(rxSig)-1).' / Fs;
    rxSig_corr = rxSig .* exp(-1j * 2 * pi * cfo_est * t_vec);
    
    % İnce Zamanlama
    best_offset = 0; best_h = 0;
    for offset = -3:3
        frameStart = bestPeak + params.Nzp + 1 + offset;
        if frameStart + ofdmLen - 1 > length(rxSig_corr), continue; end
        temp_Y = OFDM_demodulation(N, M, Ncp, rxSig_corr(frameStart : frameStart + ofdmLen - 1));
        p_energy = mean(abs(temp_Y(params.dataRows, params.np)));
        if p_energy > best_h, best_h = p_energy; best_offset = offset; end
    end
    if best_h == 0, continue; end
    
    frameStart = bestPeak + params.Nzp + 1 + best_offset;
    clean_tempOFDM = rxSig_corr(frameStart : frameStart + ofdmLen - 1);

    %% --- 4. Demodülasyon ve Resim İnşası ---
    clean_Y = OFDM_demodulation(N, M, Ncp, clean_tempOFDM);
    H_est_hw = clean_Y(params.dataRows, params.np) / (pilotValue/sqrt(params.Md));
    Y_eq_hw = clean_Y(params.dataRows, params.dataSymCols) ./ H_est_hw;
    data_bits = qamdemod(Y_eq_hw(:), M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
    
    rx_frame_id = bi2de(data_bits(1:16)', 'left-msb');
    rx_tot_raw  = bi2de(data_bits(17:32)', 'left-msb');
    
    if rx_frame_id > 0 && rx_frame_id < 2000
        start_idx = (rx_frame_id - 1) * params.payload_bits + 1;
        end_idx   = rx_frame_id * params.payload_bits;
        
        if end_idx <= length(img_buffer)
            img_buffer(start_idx:end_idx) = data_bits(params.header_bits+1:end);
            if ~ismember(rx_frame_id, received_frames_log)
                received_frames_log = [received_frames_log, rx_frame_id]; 
            end
        end

        %% --- 5. BER Analizi ---
        if end_idx <= length(full_tx_bitstream)
            perf_frame_counter = perf_frame_counter + 1;
            payload_gt = full_tx_bitstream(start_idx:end_idx); 

            for s_idx = 1:length(snr_range)
                rx_noisy = awgn(clean_tempOFDM, snr_range(s_idx), 'measured');
                Y_noisy = OFDM_demodulation(N, M, Ncp, rx_noisy);
                H_noisy = Y_noisy(params.dataRows, params.np) / (pilotValue/sqrt(params.Md));
                Y_eq_noisy = Y_noisy(params.dataRows, params.dataSymCols) ./ H_noisy;
                bits_noisy = qamdemod(Y_eq_noisy(:), M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
                total_errors(s_idx) = total_errors(s_idx) + sum(payload_gt ~= bits_noisy(params.header_bits+1:end));
            end
            total_bits_count = total_bits_count + params.payload_bits;
            ber_results = total_errors / total_bits_count;
        end
    end

    %% --- 6. Üçlü Panel Görselleştirme ---
    if isvalid(hFig) && ~isempty(received_frames_log)
        % Panel 1: Constellation Diagram
        subplot(1,3,1);
        plot(Y_eq_hw(:), 'y.', 'MarkerSize', 6); hold on;
        grid on; axis([-2 2 -2 2]); axis equal;
        title('Constellation Diagram', 'Color', 'w');
        set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w');
        hold off;

        % Panel 2: BER vs SNR Eğrisi
        subplot(1,3,2);
        semilogy(snr_range, ber_results, 'y-s', 'LineWidth', 2, 'MarkerFaceColor', 'r');
        grid on; ylim([1e-5 1]); xlim([0 40]);
        title(sprintf('BER vs SNR (Analiz: %d/%d)', perf_frame_counter, target_perf_frames), 'Color', 'w');
        xlabel('SNR (dB)'); ylabel('BER');
        set(gca, 'Color', [0.1 0.1 0.1], 'XColor', 'w', 'YColor', 'w');

        % Panel 3: Alınan Resim
        subplot(1,3,3);
        rx_matrix = reshape(img_buffer(1:total_img_bits), 8, []).';
        rx_img_data = reshape(uint8(bi2de(rx_matrix, 'left-msb')), [img_size, num_channels]);
        imshow(rx_img_data);
        title(sprintf('Görüntü: %d / %d Paket', length(received_frames_log), rx_tot_raw), 'Color', 'w');
        
        drawnow;
    end

    % --- 7. Kayıt ve Durdurma ---
    if perf_frame_counter >= target_perf_frames && length(received_frames_log) >= rx_tot_raw
        fprintf('\nSimülasyon Tamamlandı. Veriler kaydediliyor...\n');
        
        % Resim Kaydet
        imwrite(rx_img_data, fullfile(sim_folder, 'Received_Image.png'));
        
        % .mat Kaydet
        save(fullfile(sim_folder, 'BER_SNR_Results.mat'), 'snr_range', 'ber_results', 'total_bits_count');
        
        % .txt Kaydet ve Konsola Yaz
        txt_path = fullfile(sim_folder, 'Simulation_Report.txt');
        fileID = fopen(txt_path, 'w');
        
        % Rapor Metni Oluşturma 
        report_str = sprintf('====== SIMULASYON RAPORU (%s) ======\n', sim_id);
        report_str = [report_str, sprintf('Toplam Analiz Edilen Frame: %d\n', perf_frame_counter)];
        report_str = [report_str, sprintf('Toplam Bit Sayısı: %d\n', total_bits_count)];
        report_str = [report_str, sprintf('Ortalama BER (Tüm SNR): %.2e\n\n', mean(ber_results))];
        report_str = [report_str, sprintf('SNR (dB) | BER\n')];
        
        % \n hatası düzeltildi: newline kullanıldı
        report_str = [report_str, repmat('-', 1, 20), newline]; 
        
        for i = 1:length(snr_range)
            line = sprintf('%7d  | %.2e\n', snr_range(i), ber_results(i));
            report_str = [report_str, line];
        end
        
        fprintf('%s', report_str); % Konsola yazdırır
        fprintf(fileID, '%s', report_str); % Dosyaya kaydeder
        fclose(fileID);
        
        fprintf('\nDosyalar başarıyla kaydedildi: %s\n', sim_folder);
        break; 
    end
end