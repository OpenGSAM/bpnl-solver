function [R,T] = PnL_DLT_Bar(p1, p2, P1_w, P2_w)
% unknow IOP and EOP
% inputs:
%	 p1: image coordinates of the start point
%	 p2: image coordinates of the end point
%	 P1_w: 3d coordinates of the start point in world frame
%	 P2_w: 3d coordinates of the end point in world frame
% outputs:
%	 R: estimated rotation
%	 T: estimated translation	

    % normalize
    n = length(p1);	
%     p = [p1, p2];
%     [p_n , Tp] = normalization(2, p);
%     p1_n = p_n(:, 1:n); p2_n = p_n(:, (n+1):(2*n));
%     p_w = [P1_w, P2_w];
%     [p_w_n, Tp_w] = normalization(3, p_w);
%     p1_w_n = p_w_n(:, 1:n); p2_w_n = p_w_n(:, (n+1):(2*n));
	
	% get base points
	ct_w = mean([P1_w, P2_w],2);
	BP_w = [eye(3) zeros(3,1)] + kron([1 1 1 1],ct_w);
	alp1_w = getAlpha(BP_w,P1_w);
	alp2_w = getAlpha(BP_w,P2_w);

	% normal of porjected lines
	nl = getProjNorm(p1, p2);

	% matrix
	M1 = kron([1 1 1 1], [nl nl]');
	M2 = kron([alp1_w alp2_w]', [1 1 1]);
	M = M1 .* M2;
	MTM = M' * M;
	[XV XD] = xeig(MTM);
	X = normBP(XV(:,1));
	
    BP_c = reshape(X,3,4);
	[R, T] = getRT(BP_w.',BP_c.');
    
end

% size 12x1 or 3x4
function [BPN lm] = normBP(BP)
    
    flag = 0;
    if size(BP,1) == 12
        BP = reshape(BP,3,4);
        flag = 12;
    end
    
    % scale
    m = BP;
    D = [m(:,1)-m(:,4), m(:,2)-m(:,4), m(:,3)-m(:,4)]; 
    D2 = sum(D.^2);
    lm = sqrt(3/sum(D2));
    if BP(3,1) < 0
        lm = -lm;
    end
    BPN = BP * lm;    
    
    % vectorize
    if flag == 12
        BPN = BPN(:);
    end
end

function [R, T]=getRT(wpts,cpts)
  
% This routine solves the exterior orientation problem for a point cloud
%  given in both camera and world coordinates. 
  
% wpts = 3D points in arbitrary reference frame
% cpts = 3D points in camera reference frame
  
    n=size(wpts,1);
    M=zeros(3);

    ccent=mean(cpts);
    wcent=mean(wpts);

    for i=1:3
      cpts(:,i)=cpts(:,i)-ccent(i)*ones(n,1);
      wpts(:,i)=wpts(:,i)-wcent(i)*ones(n,1);
    end

    for i=1:n
       M=M+cpts(i,:)'*wpts(i,:);
    end

    [U S V]=svd(M);
    R=U*V';
%     if det(R)<0
%       R=-R;
%     end

    T=ccent'-R*wcent';
end
