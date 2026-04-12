clear all
close all
format long g
clc

data_root_shuang = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\line correpsondence\Zurich\';
data_root_zhixin = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\testdata\Zurich\';
% data_root = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\testdata\';
data2D_root = strcat(data_root_shuang, 'Road2D\');
data3D_root = strcat(data_root_shuang, 'Road3D\');
img_root = strcat(data_root_shuang, 'rawIMG\');

data2D_root1 = strcat(data_root_zhixin, 'Road2D\');
data3D_root1 = strcat(data_root_zhixin, 'Road3D\');
img_root1 = strcat(data_root_zhixin, 'rawIMG\');

imgIDs = ['10';'11';'12';'14';'15'];

total_id = 1:1:length(imgIDs);
% total_id = [3];

% num_img = size(imgIDs, 1);
num_img = 1;

ppk_fn = strcat(data_root_zhixin, 'PPK.csv');
% ppk_table = readtable(ppk_fn);
% ppkAngle_deg = [ppk_table.('omega__deg'),ppk_table.('phi__degre'),ppk_table.('kappa__deg')];

IOP_fn = strcat(data_root_zhixin, 'IOPs.txt');
% IOP_table = readtable(IOP_fn, 'ReadRowNames',true,...
%     'ReadVariableNames', false,...
%     'Delimiter',':');
H = 100;
f = 3063.829787;
cx = 3000;
cy = 2000;
% f = 3194.61012;
% cx = 3006.9761;
% cy = 1999.7363;
A = [f, 0, cx; 0, f, cy; 0, 0, 1];
Tp_true = [2682300.555,	1248467.321,	499.3150013;
    2682372.908,	1248534.016,	510.1810232;
    2682353.536,	1248493.702,	511.0665759;

           2682292.767, 1248449.989,	499.5324552;
           2682619.907,	1247190.929,	519.1806746;
           2682353.536,	1248493.702,	511.0665759;
           2682372.908,	1248534.016,	510.1810232;
           2682596.685,	1247139.906,	518.7208689];
angles_true = [10.20866588,	-3.91685179,	-24.08453992;
    -16.95594651,	-14.01605638,	154.0614436;
    -8.47190783,	4.10967421,	158.1110707;

               9.10356054,	-4.60528488,	-23.17803092;
               13.64932051,	-5.72848675,	-26.14677747;   
               -8.47190783,	 4.10967421,	158.1110707-180;
               -16.95594651,-14.01605638,	154.0614436-180;
               14.57344725,	-6.97982378,	-23.458095];
% angles_true = [180-9.51221308, -4.24642071, -26.19984393;
%     180-9.10356054, -4.60528488, -23.17803092;
%     180-(-16.95594651), -14.01605638, 154.0614436];

% IOP_calibrated = str2double(table2array(IOP_table(2:8, 1)));
% IOP_raw = str2double(table2array(IOP_table(10:16, 1)));
% f = IOP_raw(1); cx = IOP_raw(2); cy = IOP_raw(3);
% IntrinsicMatrix = [f, 0, cx; 0, f, cy; 0, 0, 1];
% radialDistortion = [0, 0];
% cameraParams = cameraParameters('IntrinsicMatrix',IntrinsicMatrix,'RadialDistortion',radialDistortion); 
%%
img_id = total_id;
nr_list = 0:1:0;
test_num = 1;
num_method = 3;
translation = zeros(length(img_id)*test_num*length(nr_list)*2, 3*num_method);
rotation = zeros(length(img_id)*test_num*length(nr_list)*2, 3*num_method);
num_lines = zeros(length(img_id), 2);
res_angles = zeros(length(nr_list), 3*num_method);
res_T = zeros(length(nr_list), 3*num_method);
num_img = size(img_id, 2);
k = 1;
euler_true = [];

for nr_idx = 1:length(nr_list)
    nr = nr_list(nr_idx);
    for idx = 1:num_img
        i = img_id(idx);
        imgID = imgIDs(i, :);
        display(imgID)

        R_true = wpk2Rotm(angles_true(idx, 1), angles_true(idx, 2), angles_true(idx, 3));
        euler_true(idx, 1:3) = rotm2eul(R_true, 'XYZ');

        img_fn = strcat('20210411_zh4_Flight_01_000', imgID, '.mat');

        pts2D_fn1 = strcat(data2D_root1, '20210411_zh4_Flight_01_000', imgID, '.mat');
        load(pts2D_fn1, 'p1','p2');
        % p1(2, :) = 4000 - p1(2, :);
        % p2(2, :) = 4000 - p2(2, :);
        pts2D_p1_raw_1 = double(p1);
        pts2D_p2_raw_1 = double(p2);
        line_width_pix_1 = vecnorm(pts2D_p2_raw_1 - pts2D_p1_raw_1);

        pts2D_fn = strcat(data2D_root, 'roads2D_', imgID, '.mat');
        load(pts2D_fn, 'roads2D')
        p1 = [];
        p2 = [];
        for idx1 = 1:length(roads2D)
            tmp = roads2D{1, idx1};
            for idx2 = 1:(height(tmp) - 1)
                p1(1:2, end+1) = transpose(tmp(idx2, :));
                p2(1:2, end+1) = transpose(tmp(idx2+1, :));
            end
        end
        % p1(2, :) = 4000 - p1(2, :);
        % p2(2, :) = 4000 - p2(2, :);

        pts2D_p1_raw = double(p1);
        pts2D_p2_raw = double(p2);
        line_width_pix = vecnorm(pts2D_p2_raw - pts2D_p1_raw);

        pts3D_fn1 = strcat(data3D_root1, '20210411_zh4_Flight_01_000', imgID, '.mat');
        load(pts3D_fn1, 'p1','p2');
        pts3D_p1_1 = double(p1);
        pts3D_p2_1 = double(p2);
        
        pts3D_fn = strcat(data3D_root, 'roads3D_', imgID, '.mat');
        load(pts3D_fn, 'roads3D')
        p1 = [];
        p2 = [];
        for idx1 = 1:length(roads3D)
            tmp = roads3D{1, idx1};
            for idx2 = 1:(height(tmp) - 1)
                p1(1:3, end+1) = transpose(tmp(idx2, :));
                p2(1:3, end+1) = transpose(tmp(idx2+1, :));
            end
        end
        pts3D_p1 = double(p1);
        pts3D_p2 = double(p2);
        % figure; hold on
        % scatter(pts2D_p1_raw(1,:), pts2D_p1_raw(2,:));
        % scatter(pts2D_p1_raw(1,:), pts2D_p1_raw(2,:));
        % % scatter3(Tp_true(i,1), Tp_true(i,2), Tp_true(i,3), 'filled');
        % hold off
        % figure; hold on
        % scatter(pts3D_p1(1,:), pts3D_p1(2,:));
        % scatter(pts3D_p1(1,:), pts3D_p1(2,:));
        % % scatter3(Tp_true(i,1), Tp_true(i,2), Tp_true(i,3), 'filled');
        % hold off
    %% filter very short lines on image
        filter = line_width_pix >= 2*cy*0.06;
        pts2D_p1_raw = pts2D_p1_raw(:, filter);
        pts2D_p2_raw = pts2D_p2_raw(:, filter);
        pts3D_p1 = pts3D_p1(:, filter);
        pts3D_p2 = pts3D_p2(:, filter);
        num_line = size(pts2D_p1_raw,2);

        GSD = getGSD(pts2D_p1_raw, pts2D_p2_raw, pts3D_p1, pts3D_p2);

        filter_1 = line_width_pix_1 >= 2*cy*0.06;
        pts2D_p1_raw_1 = pts2D_p1_raw_1(:, filter_1);
        pts2D_p2_raw_1 = pts2D_p2_raw_1(:, filter_1);
        pts3D_p1_1 = pts3D_p1_1(:, filter_1);
        pts3D_p2_1 = pts3D_p2_1(:, filter_1);

        GSD_1 = getGSD(pts2D_p1_raw_1, pts2D_p2_raw_1, pts3D_p1_1, pts3D_p2_1);
%% clear lines outside of image
        filter_x = (pts2D_p1_raw_1(1,:)<0 | pts2D_p1_raw_1(1,:)>6000) & (pts2D_p2_raw_1(1,:)<0 | pts2D_p2_raw_1(1,:)>6000);
        filter_y = (pts2D_p1_raw_1(2,:)<0 | pts2D_p1_raw_1(2,:)>4000) & (pts2D_p2_raw_1(2,:)<0 | pts2D_p2_raw_1(2,:)>4000);
        filter = filter_x | filter_y;
        pts2D_p1_raw_1 = pts2D_p1_raw_1(:, ~filter);
        pts2D_p2_raw_1 = pts2D_p2_raw_1(:, ~filter);
        pts3D_p1_1 = pts3D_p1_1(:, ~filter);
        pts3D_p2_1 = pts3D_p2_1(:, ~filter);
        num_line_1 = size(pts2D_p1_raw_1,2);

        num_lines(idx, 1) = num_line;
        num_lines(idx, 2) = num_line_1;
        
        for t = 1:test_num
%% add noise to endpoints on image
% %             noise1 = randi([-nr, nr], 2, num_line);
%             noise1 = normrnd(0, nr, [2, num_line]);
%             pts2D_p1 = pts2D_p1_raw + noise1;
% %             noise2 = randi([-nr, nr], 2, num_line);
%             noise2 = normrnd(0, nr, [2, num_line]);
%             pts2D_p2 = pts2D_p2_raw + noise2;

            pts2D_p1 = pts2D_p1_raw;
            pts2D_p2 = pts2D_p2_raw;

            pts2D_p1_1 = pts2D_p1_raw_1;
            pts2D_p2_1 = pts2D_p2_raw_1;
%% PnL DLT LS, unknown IOP
            method_idx = 1;
            [K, Rp, T] = PnL_DLT_LS(pts2D_p1, pts2D_p2, pts3D_p1, pts3D_p2);
            X_W = [];
            for pt_i=1:num_line
                X_W(1:4, 2*pt_i-1) = [pts3D_p1(1:3, pt_i);1];
                X_W(1:4, 2*pt_i) = [pts3D_p2(1:3, pt_i);1];
            end
            % angles = rot2eulerTXX(-Rp, angles_true(i,:));
            % disp(-Rp);
            Rp = diag([-1; 1; -1]) * Rp;
            angles = rad2deg(rotm2eul(Rp, 'XYZ'));

            [x_off, y_off, z_off] = evaluateXYZ(GSD, H, T.'-Tp_true(i,:));
            disp('DLT LS method using lines extracted from images')
            disp('angle:'); disp(angles);
            disp('T:'); disp(T.');
            % disp('IOP:'); disp(K);
            rotation(2*idx-1, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles;
            translation(2*idx-1, 1+(method_idx-1)*3:(method_idx-1)*3+3) = T';
            [ER, ET, Ep] = errors(Rp, T, R_true, Tp_true(idx, 1:3)', X_W);
            Rp1 = Rp;

            [K, Rp, T] = PnL_DLT_LS(pts2D_p1_1, pts2D_p2_1, pts3D_p1_1, pts3D_p2_1);
            angles = rot2eulerTXX(Rp, angles_true(i,:));
            % Rp = diag([-1; 1; -1]) * Rp;
            angles = rad2deg(rotm2eul(Rp, 'XYZ'));
            [x_off, y_off, z_off] = evaluateXYZ(GSD_1, H, T.'-Tp_true(i,:));
            disp('DLT LS method using lines projected from roads')
            disp('angle:'); disp(angles);
            disp('T:'); disp(T.');
            % disp('IOP:'); disp(K);
            rotation(2*idx, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles;
            translation(2*idx, 1+(method_idx-1)*3:(method_idx-1)*3+3) = T';
            [ER, ET, Ep] = errors(Rp, T, R_true, Tp_true(idx, 1:3)', X_W);
%% PnL DLT SVD, unknown IOP
%             method_idx = method_idx + 1;
%             [K, Rp, T] = PnL_DLT_LS(pts2D_p1, pts2D_p2, pts3D_p1, pts3D_p2);
%             angles = rot2eulerTXX(Rp, angles_true(i,:));
%             [x_off, y_off, z_off] = evaluateXYZ(GSD, H, T.'-Tp_true(i,:));
%             disp('DLT SVD method')
%             disp('angle:'); disp(angles);
%             disp('T:'); disp(T.');
%             disp('IOP:'); disp(K);
%             angles_off(k, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles-angles_true(i,:);
%             T_off(k, 1+(method_idx-1)*3:(method_idx-1)*3+3) = [x_off, y_off, z_off];
%% give IOP and normalize
            pts2D_p1n = zeros(size(pts2D_p1));
            pts2D_p2n = zeros(size(pts2D_p2));
            pts2D_p1n(1, :) = (pts2D_p1(1, :) - cx) / f;
            pts2D_p1n(2, :) = (pts2D_p1(2, :) - cy) / f;
            pts2D_p2n(1, :) = (pts2D_p2(1, :) - cx) / f;
            pts2D_p2n(2, :) = (pts2D_p2(2, :) - cy) / f;
            
        %     normalize
            pts3D_Tnorm = mean(pts3D_p1');
        %     pts3D_Tnorm = 0;
            pts3D_p1_norm = pts3D_p1 - pts3D_Tnorm';
            pts3D_p2_norm = pts3D_p2 - pts3D_Tnorm';
        %     pts3D_Snorm = max(pts3D_norm); disp('norm by max');
        %     pts3D_Snorm = std(pts3D_norm); disp('norm by std');
            pts3D_Snorm = 1;     

            pts2D_p1n_1 = zeros(size(pts2D_p1_1));
            pts2D_p2n_1 = zeros(size(pts2D_p2_1));
            pts2D_p1n_1(1, :) = (pts2D_p1_1(1, :) - cx) / f;
            pts2D_p1n_1(2, :) = (pts2D_p1_1(2, :) - cy) / f;
            pts2D_p2n_1(1, :) = (pts2D_p2_1(1, :) - cx) / f;
            pts2D_p2n_1(2, :) = (pts2D_p2_1(2, :) - cy) / f;
        %     normalize
            pts3D_Tnorm_1 = mean(pts3D_p1_1');
            pts3D_p1_norm_1 = pts3D_p1_1 - pts3D_Tnorm_1';
            pts3D_p2_norm_1 = pts3D_p2_1 - pts3D_Tnorm_1';
        %     pts3D_Snorm = max(pts3D_norm); disp('norm by max');
        %     pts3D_Snorm = std(pts3D_norm); disp('norm by std');
            pts3D_Snorm_1 = 1;    
%% PnL DLT, barycentric coorsd
            method_idx = method_idx + 1;
            [Rp, T] = PnL_DLT_Bar(pts2D_p1n, pts2D_p2n, pts3D_p1_norm, pts3D_p2_norm);
            T_pnl = -Rp'*T + pts3D_Tnorm';
%             T_pnl = -Rp'*T;
            angles = rot2eulerTXX(Rp, angles_true(i,:));
            [x_off, y_off, z_off] = evaluateXYZ(GSD, H, T_pnl.'-Tp_true(i,:));
            disp('DLT bar method using lines extracted from images')
            disp('angle:'); disp(angles);
            disp('T:'); disp(T_pnl.');
            rotation(2*idx-1, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles;
            translation(2*idx-1, 1+(method_idx-1)*3:(method_idx-1)*3+3) = T_pnl';

            [Rp, T] = PnL_DLT_Bar(pts2D_p1n_1, pts2D_p2n_1, pts3D_p1_norm_1, pts3D_p2_norm_1);
            T_pnl = -Rp'*T + pts3D_Tnorm_1';
%             T_pnl = -Rp'*T;
            angles = rot2eulerTXX(Rp, angles_true(i,:));
            [x_off, y_off, z_off] = evaluateXYZ(GSD_1, H, T_pnl.'-Tp_true(i,:));
            disp('DLT bar method using lines projected from roads')
            disp('angle:'); disp(angles);
            disp('T:'); disp(T_pnl.');
            rotation(2*idx, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles;
            translation(2*idx, 1+(method_idx-1)*3:(method_idx-1)*3+3) = T_pnl';
%% ASPnL, known IOP
            method_idx = method_idx + 1;
            [Rp, T, lineID1, lineID2] = ASPnL(pts2D_p1n, pts2D_p2n, pts3D_p1_norm, pts3D_p2_norm);
            T_pnl = -Rp'*T + pts3D_Tnorm';
            angles = rot2eulerTXX(Rp, angles_true(i,:));
            disp('ASPnL method using lines extracted from images')
            disp('angle:'); disp(angles);
            disp('T:'); disp(T_pnl.');
            [x_off, y_off, z_off] = evaluateXYZ(GSD, H, T_pnl.'-Tp_true(i,:));
            rotation(2*idx-1, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles;
            translation(2*idx-1, 1+(method_idx-1)*3:(method_idx-1)*3+3) = T_pnl';

            [Rp, T, lineID1_1, lineID2] = ASPnL(pts2D_p1n_1, pts2D_p2n_1, pts3D_p1_norm_1, pts3D_p2_norm_1);
            T_pnl = -Rp'*T + pts3D_Tnorm_1';
            angles = rot2eulerTXX(Rp, angles_true(i,:));
            disp('ASPnL method using lines projected from roads')
            disp('angle:'); disp(angles);
            disp('T:'); disp(T_pnl.');
            [x_off, y_off, z_off] = evaluateXYZ(GSD, H, T_pnl.'-Tp_true(i,:));
            rotation(2*idx, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles;
            translation(2*idx, 1+(method_idx-1)*3:(method_idx-1)*3+3) = T_pnl';
            
            if nr == 0 && t == 1
                rawImg=imread(strcat(img_root, '20210411_zh4_Flight_01_000', imgID, '.JPG'));
                info = imfinfo(strcat(img_root, '20210411_zh4_Flight_01_000', imgID, '.JPG'));
                hasField = isfield(info, 'Orientation');
                % figure, imshow(rawImg)
                % hold on
                if hasField
                    if info.Orientation == 3
                        rawImg = imrotate(rawImg, 180);
                    end
                end
                figure, imshow(rawImg)
                hold on
                for j = 1:num_line
                    plot([pts2D_p1(1,j),pts2D_p2(1,j)], [pts2D_p1(2,j),pts2D_p2(2,j)],'Color','b','LineWidth',3)
                    % plot([pts2D_p1(1,j),pts2D_p2(1,j)], [pts2D_p1(2,j),pts2D_p2(2,j)],'Color','r','LineWidth',3)
                    scatter(pts2D_p1(1,j), pts2D_p1(2,j),'cyan','LineWidth',3)
                    scatter(pts2D_p1(1,j), pts2D_p1(2,j),'r','LineWidth',3)
%                     text(pts2D_p1(1,j), pts2D_p1(2,j), num2str(j))  
                end
                for j = 1:num_line_1
                    plot([pts2D_p1_1(1,j),pts2D_p2_1(1,j)], [pts2D_p1_1(2,j),pts2D_p2_1(2,j)],'Color','green','LineWidth',2)
                    scatter(pts2D_p1_1(1,j), pts2D_p1_1(2,j),'cyan','LineWidth',2)
                    scatter(pts2D_p1_1(1,j), pts2D_p1_1(2,j),'r','LineWidth',2)
                end
                plot([pts2D_p1(1,lineID1),pts2D_p2(1,lineID1)], [pts2D_p1(2,lineID1),pts2D_p2(2,lineID1)],'Color','red','LineWidth',3)
                plot([pts2D_p1_1(1,lineID1_1),pts2D_p2_1(1,lineID1_1)], [pts2D_p1_1(2,lineID1_1),pts2D_p2_1(2,lineID1_1)],'Color','red','LineWidth',3)
                hold off
            end
            

%% ransac3, known IOP
%             method_idx = method_idx + 1;
%             [Rp, T] = RANSAC(pts2D_p1n, pts2D_p2n, pts3D_p1_norm, pts3D_p2_norm, 3);
%             T_pnl = -Rp'*T + pts3D_Tnorm';
%             angles = rot2eulerTXX(Rp, angles_true(i,:));
%             disp('RANSAC method')
%             disp('angle:'); disp(angles);
%             disp('T:'); disp(T_pnl.');
%             [x_off, y_off, z_off] = evaluateXYZ(GSD, H, T_pnl.'-Tp_true(i,:));
% 
%             angles_off(k, 1+(method_idx-1)*3:(method_idx-1)*3+3) = angles-angles_true(i,:);
%             T_off(k, 1+(method_idx-1)*3:(method_idx-1)*3+3) = [x_off, y_off, z_off];
            
            k = k+1;

        end
        
    end
%     res_T(nr_idx,:) = trimmean(abs(T_off(1+(nr_idx-1)*test_num*num_img: nr_idx*test_num*num_img, :)), 95);
%     res_angles(nr_idx,:) = trimmean(abs(angles_off(1+(nr_idx-1)*test_num*num_img: nr_idx*test_num*num_img, :)), 95);
    % res_T(nr_idx,:) = median(abs(T_off(1+(nr_idx-1)*test_num*num_img: nr_idx*test_num*num_img, :)));
    % res_angles(nr_idx,:) = median(abs(angles_off(1+(nr_idx-1)*test_num*num_img: nr_idx*test_num*num_img, :)));

end








