function params = OFDM_define_params()
% OFDM_DEFINE_PARAMS  CP-OFDM sistemi için tüm sabit parametreleri tanımlar.
% Görüntü İletimi ve Header tanımları eklenmiştir.

%% ====================== Temel Parametreler =============================
params.N   = 16;    
params.M   = 128;   
params.Ncp = 16;    

%% ====================== Alt Taşıyıcı Bölümleme ========================
params.Mz = ceil(0.0666 * params.M);            
params.Md = 100;                                  
params.Mp = params.M - params.Md - params.Mz;    

params.dataRows  = params.Mz + 1 : params.Mz + params.Md;   
params.guardRows = [1:params.Mz, params.Mz+params.Md+1:params.M]; 

%% ====================== Pilot Sembolü ==================================
params.np         = 8;          
params.pilotValue = 10 + 10i;   
params.dataSymCols = setdiff(1:params.N, params.np);  

%% ====================== Modülasyon =====================================
params.M_mod = 4;       % QPSK
params.M_bits = log2(params.M_mod);

params.N_syms_perfram = (params.N - 1) * params.Md;          % 1500
params.N_bits_perfram = params.N_syms_perfram * params.M_bits; % 3000

% [ÖNEMLİ] Görüntü İletimi İçin Frame Paketi Tanımları
params.header_bits  = 32; % 16 bit Frame ID + 16 bit Total Frames
params.payload_bits = params.N_bits_perfram - params.header_bits; % 2968 bit net veri taşıma

%% ====================== Sıfır Dolgu & Preamble =========================
params.Nzp = 50;
params.preamble = zadoffChuSeq(25, 193);

%% ====================== RF Parametreleri ===============================
params.rfTxFreq        = 2.5e9;   
params.MasterClockRate = 20e6;
params.Fs              = 200e3;
params.USRPGain        = 50;  % Gerekirse donanımda optimize edilebilir
params.RxGain          = 50;
params.InterpolationFactor = params.MasterClockRate / params.Fs;

%% ====================== Türetilmiş Uzunluklar & Senkronizasyon =========
params.ofdmLen   = params.N * (params.M + params.Ncp);
params.pLen      = length(params.preamble);
params.unitFrame = params.pLen + params.Nzp + 2 * params.ofdmLen;

params.matchedFilter = conj(params.preamble(end:-1:1));
params.halfLen       = floor(params.pLen / 2);
params.preamble_h1   = params.preamble(1 : params.halfLen);
params.preamble_h2   = params.preamble(params.halfLen + 1 : 2 * params.halfLen);

end