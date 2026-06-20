%% ========================================================================
%  SISO CP-OFDM Unified Receiver - AV DEMULTIPLEXER & ARCHIVE
%  ========================================================================
clear; clc; close all;

params = OFDM_define_params();
N = params.N; M = params.M; Ncp = params.Ncp; M_mod = params.M_mod; Md = params.Md;
Fs = params.Fs; pLen = length(params.preamble); matchedFilter = conj(params.preamble(end:-1:1));
halfLen = floor(pLen / 2); preamble_h1 = params.preamble(1:halfLen); preamble_h2 = params.preamble(halfLen+1:end);

video_resolution = [160, 160]; num_channels = 3; total_img_bits = prod(video_resolution) * num_channels * 8; 

%% KLASÖR HAZIRLIĞI
klasor = 'Alinan_AV_Arsivi';
if ~exist(klasor, 'dir'), mkdir(klasor); end
zaman = datestr(now, 'HHMMSS');
vid_dosya = sprintf('%s/SDR_Video_%s.mp4', klasor, zaman);
aud_dosya = sprintf('%s/SDR_Ses_%s.wav', klasor, zaman);

%% 1. HAM SİNYAL KAYDI
radio = comm.SDRuReceiver('Platform', 'B200', 'SerialNum', findsdru().SerialNum, ...
    'MasterClockRate', params.MasterClockRate, 'CenterFrequency', params.rfTxFreq, 'Gain', params.RxGain, ...
    'DecimationFactor', params.MasterClockRate / Fs, 'SamplesPerFrame', 10000, 'OutputDataType', 'double'); 

Kayit_Suresi = 130; % Tüm veriyi yakalamak için geniş tutuldu
raw_rx = zeros(Kayit_Suresi * Fs, 1); alinan = 0;
fprintf('====== %d Saniye Kayıt Yapılıyor ======\n', Kayit_Suresi);
while alinan < length(raw_rx)
    [rxSig, len] = radio();
    if len > 0, v_rx = rxSig(1:len); if alinan+len > length(raw_rx), v_rx = v_rx(1:length(raw_rx)-alinan); end
    raw_rx(alinan+1 : alinan+length(v_rx)) = v_rx; alinan = alinan + length(v_rx); end
end
release(radio); fprintf('Kayıt Bitti. Ayrıştırma Başlıyor...\n');

%% 2. DEMULTIPLEXING & DSP ÇÖZÜMLEME
mfOut = abs(conv(raw_rx, matchedFilter));
[~, locs] = findpeaks(mfOut, 'MinPeakHeight', 0.45 * sqrt(mean(abs(raw_rx).^2)) * pLen, 'MinPeakDistance', params.unitFrame * 0.8);

audio_buffer = []; locked_aud_pkts = 0;
img_buffer = zeros(total_img_bits, 1); current_vid_id = -1;

v_writer = VideoWriter(vid_dosya, 'MPEG-4'); v_writer.FrameRate = 15; open(v_writer);

fprintf('Toplam %d paket işleniyor...\n', length(locs));
for i = 1:length(locs)
    if mod(i, 500) == 0, fprintf('>>> %d / %d paket çözüldü...\n', i, length(locs)); end
    bestP = locs(i);
    if bestP - pLen + 1 < 1 || bestP + params.ofdmLen + params.Nzp + 2 > length(raw_rx), continue; end
    
    rxPre = raw_rx(bestP-pLen+1:bestP);
    cfo = angle(sum(rxPre(halfLen+1:end) .* conj(preamble_h2)) * conj(sum(rxPre(1:halfLen) .* conj(preamble_h1)))) * Fs / (2 * pi * halfLen);
    
    b_en = 0; b_off = 0;
    for off = -2:2
        f_s = bestP + params.Nzp + 1 + off;
        cY = OFDM_demodulation(N, M, Ncp, raw_rx(f_s : f_s + params.ofdmLen - 1) .* exp(-1j * 2 * pi * cfo * ((0:params.ofdmLen-1).'/Fs)));
        en = mean(abs(cY(params.dataRows, params.np)).^2);
        if en > b_en, b_en = en; b_off = off; end
    end
    
    f_s = bestP + params.Nzp + 1 + b_off;
    cY = OFDM_demodulation(N, M, Ncp, raw_rx(f_s : f_s + params.ofdmLen - 1) .* exp(-1j * 2 * pi * cfo * ((0:params.ofdmLen-1).'/Fs)));
    H = cY(params.dataRows, params.np) / (params.pilotValue / sqrt(Md));
    Y_eq = cY(params.dataRows, params.dataSymCols) ./ H;
    for col = 1:size(Y_eq, 2)
        decs = qammod(qamdemod(Y_eq(:, col), M_mod, 'UnitAveragePower', true), M_mod, 'UnitAveragePower', true);
        Y_eq(:, col) = Y_eq(:, col) .* exp(-1j * angle(mean(Y_eq(:, col) .* conj(decs))));
    end
    bits = qamdemod(reshape(Y_eq, [], 1), M_mod, 'OutputType', 'bit', 'UnitAveragePower', true);
    
    vid_id = bi2de(bits(1:16)', 'left-msb');
    pkt_id = bi2de(bits(17:32)', 'left-msb');
    tot_pkts = bi2de(bits(33:48)', 'left-msb');
    payload = bits(49:end);
    
    if vid_id == 0 % SES
        if locked_aud_pkts == 0, locked_aud_pkts = tot_pkts; audio_buffer = repmat([1;0;0;0;0;0;0;0], (tot_pkts*params.payload_bits)/8, 1); end
        if pkt_id > 0 && pkt_id <= locked_aud_pkts
            audio_buffer((pkt_id-1)*params.payload_bits+1 : pkt_id*params.payload_bits) = payload;
        end
    elseif vid_id > 0 && vid_id <= 300 % GÖRÜNTÜ
        if (vid_id > current_vid_id && (vid_id - current_vid_id) <= 5) || current_vid_id == -1
            if current_vid_id ~= -1
                rx_mat = reshape(img_buffer(1:total_img_bits), 8, []).';
                rx_img = reshape(bi2de(rx_mat, 'left-msb'), [video_resolution(1), video_resolution(2), num_channels]);
                for ch = 1:3, rx_img(:,:,ch) = medfilt2(rx_img(:,:,ch), [3 3]); end
                writeVideo(v_writer, uint8(rx_img));
            end
            current_vid_id = vid_id;
        end
        if vid_id == current_vid_id
            s_idx = (pkt_id-1)*params.payload_bits+1;
            if s_idx+params.payload_bits-1 <= length(img_buffer), img_buffer(s_idx:s_idx+params.payload_bits-1) = payload; end
        end
    end
end
close(v_writer);

%% 3. SES TEMİZLEME VE KAYDETME
if isempty(audio_buffer)
    fprintf('\n[UYARI] Havadan hiç ses paketi yakalanamadı! (RX geç başlatılmış olabilir).\nSistemin çökmemesi için sessizlik dosyası oluşturuluyor...\n');
    y_clean = zeros(8000 * 9, 1); % 9 saniyelik sıfır (sessizlik) dalgası
else
    % Ses paketleri başarıyla geldiyse dönüştür ve temizle
    y_rec_uint8 = bi2de(reshape(audio_buffer, 8, []).', 'left-msb');
    y_rec = (double(y_rec_uint8) / 127.5) - 1;
    y_clean = medfilt1(y_rec, 5); 
end

audiowrite(aud_dosya, y_clean, 8000);

%% 4. FINAL OYNATICI
fprintf('\n=======================================================\n');
fprintf('İşlem Tamam! Alınan veriler arşive kaydedildi:\n Video: %s\n Ses: %s\n', vid_dosya, aud_dosya);
fprintf('=======================================================\n');

figure('Name', 'SDR AV Player', 'Color', 'k');
v_p = VideoReader(vid_dosya); sound(y_clean, 8000); tic;
while hasFrame(v_p), imshow(readFrame(v_p)); drawnow; while toc < v_p.CurrentTime, pause(0.005); end; end