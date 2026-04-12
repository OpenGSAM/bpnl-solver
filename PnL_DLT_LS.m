function [K, R, T] = PnL_DLT_LS(p1, p2, P1_w, P2_w)
% unknow IOP and EOP
% inputs:
%	 p1: image coordinates of the start point
%	 p2: image coordinates of the end point
%	 P1_w: 3d coordinates of the start point in world frame
%	 P2_w: 3d coordinates of the end point in world frame
% outputs:
%	 R: estimated rotation
%	 T: estimated translation

%% normalize
n = length(p1);	
p = [p1, p2];
[p_n , Tp] = normalization(2, p);
p1_n = p_n(:, 1:n); p2_n = p_n(:, (n+1):(2*n));
p_w = [P1_w, P2_w];
[p_w_n, Tp_w] = normalization(3, p_w);
p1_w_n = p_w_n(:, 1:n); p2_w_n = p_w_n(:, (n+1):(2*n));

nl = getProjNorm(p1_n,p2_n);

M1 = kron([1 1 1], [nl nl]');
M2 = kron([p1_w_n p2_w_n]', [1 1 1]);
M = [M1 .* M2 [nl nl]'];
D = ones(2*n,1);

MTM = M' * diag(D) * M;
[XV XD] = xeig(MTM);
P = XV(:,1); % P is the projection tranformation, including IOP and EOP.

% [~, ~, V] = svd(M);
% P = V(:, 12);

P = reshape(P, 3, 4);
P = inv(Tp) * P * Tp_w;
% P = reshape(P, 12, 1);

[K, R, T] = KRt_from_P(P);
T = -R'*T;
end

function [K, R, T] = P2KRT(P)
P = P ./ P(12);
P1 = [P(1),P(2),P(3);P(5),P(6),P(7);P(9),P(10),P(11)];
P2 = [-P(4);-P(8);-1];
T = inv(P1)* P2;
%% QR decomposition
P_new = reshape(P, 3, 4);
[RT, K] = qr(P_new(1:3, 1:3));
R = RT';
R = [-1,0,0;0,1,0;0,0,-1] * R;
end
