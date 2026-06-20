function params = OFDM_define_params()
% OFDM_DEFINE_PARAMS  FEC ve Comb-Type Pilot destekli CP-OFDM parametreleri.

%% ====================== Temel Parametreler =============================
params.N   = 16;    % OFDM sembol sayısı (Sütun sayısı)
params.M   = 128;   % FFT boyutu (Toplam alt taşıyıcı sayısı)
params.Ncp = 16;    % Cyclic Prefix uzunluğu

%% ====================== Alt Taşıyıcı Bölümleme ========================
params.Mz = ceil(0.0666 * params.M);            % Koruma/DC bandı (9 taşıyıcı)
params.Md = 100;                                  % Toplam aktif taşıyıcı sayısı
params.dataRows = params.Mz + 1 : params.Mz + params.Md;   % Aktif bant (10:109)

%% ====================== Comb-Type Pilot Yapısı =========================
% Aktif taşıyıcılar arasına her 8 taşıyıcıda bir sürekli pilot yerleştirilir (Comb-type)
params.pilotRows = params.dataRows(1:8:end); 
params.dataDataRows = setdiff(params.dataRows, params.pilotRows);

params.N_pilot_per_sym = length(params.pilotRows);    % Sembol başına pilot sayısı
params.N_data_per_sym  = length(params.dataDataRows); % Sembol başına gerçek veri sayısı
params.pilotValue      = 10 + 10i;                     % Referans pilot genliği

%% ====================== Modülasyon ve FEC (Kanal Kodlama) ==============
params.M_mod = 4;       % QPSK modülasyonu
params.M_bits = log2(params.M_mod);

% Trellis Yapısı Tanımı (K=7, Standart NASA Jpl jeneratör polinomları [171, 133])
params.trellis = poly2trellis(7, [171 133]);
params.tblen = 32;      % Viterbi geriye izleme derinliği

% Frame başına düşen toplam kodlu ve kodsuz bit hesabı
params.N_syms_perfram = params.N_data_per_sym * params.N; 
params.N_coded_bits_perfram = params.N_syms_perfram * params.M_bits;

% Rate 1/2 kodlama ve 6 kuyruk biti (tail bits) düşüldükten sonraki net bilgi biti sayısı
params.N_bits_perfram = (params.N_coded_bits_perfram / 2) - 6;

%% ====================== Sıfır Dolgu & Preamble ==========================
params.Nzp = 50;
params.preamble = zadoffChuSeq(25, 193);

%% ====================== RF Parametreleri ===============================
params.rfTxFreq        = 2.5e9;
params.MasterClockRate = 20e6;
params.Fs              = 2e6;
params.USRPGain        = 55;
params.RxGain          = 60;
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