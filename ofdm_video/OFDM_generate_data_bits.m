function data_info_bit = OFDM_generate_data_bits(params)
% OFDM_GENERATE_DATA_BITS  İletilecek bitleri üretir.
%   OTFS_generate_data_bits ile birebir aynı yapıdadır.

N_bits_perfram = params.N_bits_perfram;

Message           = 'HELLO OFDM';
MessageLength     = length(Message) + 5;
MessageBitsLength = MessageLength * 7;
MessageNum        = floor(N_bits_perfram / MessageBitsLength);

Mest = zeros(MessageNum * MessageLength, 1);
for i = 0:MessageNum - 1
    Mest(i * MessageLength + (1:MessageLength)) = ...
        sprintf('%s %03d\n', Message, i);
end
MessageBits = de2bi(Mest, 7, 'left-msb');
% Alıcının referans üreteci de artık harf harf (satır satır) dizmeli:
txBitStream = reshape(MessageBits.', [], 1);
txBitStream   = [txBitStream; zeros(N_bits_perfram - length(txBitStream), 1)];
data_info_bit = txBitStream(1:N_bits_perfram);
end