function params = OFDM_define_params()
% OFDM_DEFINE_PARAMS  CP-OFDM sistemi için tüm sabit parametreleri tanımlar.
%                     OTFS_define_params ile birebir aynı yapıdadır.
%
% Kanal tahmini yaklaşımı:
%   OTFS'te pilot tek bir DD hücresinde, tüm grid skaler bölünüyor.
%   OFDM'de ise her taşıyıcının farklı H[k] var.
%   Bu yüzden pilot olarak TAM BİR OFDM SEMBOLÜ (np. sütunun tamamı)
%   kullanılır; alıcı her taşıyıcı için H[k] = Y[k,np] / pilotValue
%   ile per-subcarrier kanal tahmini yapar.

%% ====================== Temel Parametreler =============================
params.N   = 16;    % OFDM sembol sayısı  (= OTFS N)
params.M   = 128;   % FFT boyutu          (= OTFS M)
params.Ncp = 16;    % CP uzunluğu         (= OTFS Ncp)

%% ====================== Alt Taşıyıcı Bölümleme ========================
params.Mz = ceil(0.0666 * params.M);            % Koruma/DC bandı  (9)
params.Md = 100;                                  % Veri taşıyıcısı sayısı
params.Mp = params.M - params.Md - params.Mz;    % Pilot/guard bölgesi (19)

% İndis aralıkları (1-tabanlı, satır = taşıyıcı)
params.dataRows  = params.Mz + 1 : params.Mz + params.Md;   % veri taşıyıcıları
params.guardRows = [1:params.Mz, params.Mz+params.Md+1:params.M]; % guard+DC

%% ====================== Pilot Sembolü ==================================
% np. OFDM sembolü (sütun) pilot sembolü olarak ayrılır.
% O sütundaki tüm Md veri taşıyıcısı pilotValue ile doldurulur.
% Geri kalan N-1 sembol veri taşır.
params.np         = 8;          % Pilot sembol indisi (sütun)
params.pilotValue = 10 + 10i;   % OTFS ile aynı pilot değeri

% Veri sembolü indisleri (pilot sembolü çıkarılmış)
params.dataSymCols = setdiff(1:params.N, params.np);  % 15 adet

%% ====================== Modülasyon =====================================
params.M_mod = 4;       % QPSK
params.M_bits = log2(params.M_mod);

% Toplam veri sembolü: (N-1) sembol × Md taşıyıcı
params.N_syms_perfram = (params.N - 1) * params.Md;          % 1500
params.N_bits_perfram = params.N_syms_perfram * params.M_bits; % 3000

%% ====================== Sıfır Dolgu ====================================
params.Nzp = 50;

%% ====================== Preamble (Zadoff-Chu) ==========================
params.preamble = zadoffChuSeq(25, 193);

%% ====================== RF Parametreleri ===============================
params.rfTxFreq        = 2.5e9;   % OTFS ile aynı
params.MasterClockRate = 20e6;
params.Fs              = 200e3;
params.USRPGain        = 50;
params.RxGain          = 50;
params.InterpolationFactor = params.MasterClockRate / params.Fs;

%% ====================== Türetilmiş Uzunluklar ==========================
params.ofdmLen   = params.N * (params.M + params.Ncp);
params.pLen      = length(params.preamble);
params.unitFrame = params.pLen + params.Nzp + 2 * params.ofdmLen;

%% ====================== Senkronizasyon ================================
params.matchedFilter = conj(params.preamble(end:-1:1));
params.halfLen       = floor(params.pLen / 2);
params.preamble_h1   = params.preamble(1 : params.halfLen);
params.preamble_h2   = params.preamble(params.halfLen + 1 : 2 * params.halfLen);

end