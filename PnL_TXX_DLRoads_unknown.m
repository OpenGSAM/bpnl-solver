clear all
close all
format long g
warning('off', 'all')
clc

data_root = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\Correspondence_deepfeature_corrected\Zurich\';
data_root_shuang = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\line correpsondence\Zurich\';
data_root_zhixin = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\testdata\Zurich\';

% data_path = strcat(data_root, 'Zurich_DLres\');
data_path = strcat(data_root, 'Zurich_BAreference_more\');
results_ransac_modified_root = strcat(data_path, 'results_ransac_modified/');
roadnetwork_fn = 'C:\Users\tian133\OneDrive - purdue.edu\Projects\VBN\data\RoadNetworks\Zurich\ZurichRoadsNetwork.csv';

img_root = strcat(data_root_shuang, 'rawIMG\');

imgIDs = ['02'; '10'; '11'; '12'; '14'; '15'; '17'; '18';'24';'25';'26';'27';'28';'29';'30'];
% imgIDs = ['02';'10';'11';'12';'14';'15'];
imgIDs = ['10';'11'; '12'; '14'; '15'; '17'; '18';'24';'25';'26';'27';'28';'29';'30'];
imgIDs = ['10';'11'; '12'; '14'; '15'; '16'; '17'; '18'; '19'; '20'; '21'; '22'; '24';'25';'26';'27';'28';'29';'30'];
% imgIDs = ['10';'11'; '12'; '13'; '14'; '15'; '16'; '17'; '18'; '19'; '20'; '22'; '24';'25';'26';'27';'28';'29';'30'];
total_id = 1:1:size(imgIDs, 1);
num_img = size(imgIDs, 1);

eops_fn = strcat(data_root, 'EOP_highest.csv');
eops_table = readtable(eops_fn);
translation_eop = eops_table(:,16:18);
translation_eop = table2array(translation_eop);
rotation_eop = eops_table(:,19:21);
rotation_eop = table2array(rotation_eop);
EOP_ID_ = eops_table(:,1); EOP_ID_ = table2array(EOP_ID_); EOP_ID = [];
for i=1:length(EOP_ID_)
    ID = EOP_ID_{i}; ID = split(ID, '.'); ID = ID{1}(24:28);
    EOP_ID(i,1) = str2num(ID);
end

num_img = 430; 
total_id = 1:1:num_img; imgIDs=[];
for i=1:(num_img)
    % imgIDs(i,1) = EOP_ID(i+8);
    imgIDs(i,1) = EOP_ID(i);
end

% angles_true = []; translations_true = [];
% for i=1:length(imgIDs)
%     id = find(EOP_ID == (imgIDs(i,:)));
%     angles_true(i, 1:3) = rotation_eop(id, :);
%     translations_true(i, 1:3) = translation_eop(id, :);
% end

eops_fn = strcat(data_root, 'EOP_highest.csv');
[angles_true_highest, translations_true_highest] = getEOPs(eops_fn);

eops_fn = strcat(data_root, 'EOP_medium.csv');
[angles_true_medium, translations_true_medium] = getEOPs(eops_fn);

eops_fn = strcat(data_root, 'EOP.csv');
[angles_true_low, translations_true_low] = getEOPs(eops_fn);

ppk_fn = strcat(data_root_zhixin, 'PPK.csv');
% ppk_table = readtable(ppk_fn);
% ppkAngle_deg = [ppk_table.('omega__deg'),ppk_table.('phi__degre'),ppk_table.('kappa__deg')];
IOP_fn = strcat(data_root_zhixin, 'IOPs.txt'); H = 100; f = 3063.829787; cx = 3000; cy = 2000;
% f = 3194.61012; cx = 3006.9761; cy = 1999.7363;
K = [f, 0, cx; 
    0, f, cy; 
    0, 0, 1];
focalLength    = [f, f]; 
principalPoint = [cx, cy];
imageSize      = [6000, 4000];
intrinsics = cameraIntrinsics(focalLength,principalPoint,imageSize);



%%
img_id = total_id;
% img_id = [9:1:17, 23:1:88, 185:1:192, 422:1:426];
% img_id = [36, 38, 39, 40, 42:1:46];
% img_id = [45];

num_method = 4;
translation = zeros(length(img_id), 3*num_method);
rotation = zeros(length(img_id), 3*num_method);

translation_error = zeros(length(img_id), 3*num_method);
rotation_error = zeros(length(img_id), 3*num_method);
reprojection_error = zeros(length(img_id), 3*num_method);

num_lines = zeros(length(img_id), 3);

num_img = size(img_id, 2);

rot_noise_std_list = [0]; trsl_noise_std_list = [3, 5, 8, 10, 13, 15, 18];

trsl_noise_std_list = [3];

rot_noise_std_list = [8]; trsl_noise_std_list = [8];
lambda = 1.0; 
% trsl_noise_std_list = [0];
for rot_noise_std_list_i = 1:length(rot_noise_std_list)
    rot_noise_std = rot_noise_std_list(rot_noise_std_list_i);
for trsl_noise_std_list_i = 1:length(trsl_noise_std_list)
    trsl_noise_std = trsl_noise_std_list(trsl_noise_std_list_i);
    % rot_noise_std = trsl_noise_std;
    if rot_noise_std==trsl_noise_std && trsl_noise_std==1
        continue;
    % elseif rot_noise_std==15 && trsl_noise_std<15
    %     continue;

    else
    img_file_ids = [];
    eulers = []; Ts = []; f_values = [];
    eulers_ref = []; Ts_ref = [];
    eulers_error = []; Ts_error = [];
    eulers_init = []; Ts_init = []; area_ratio = [];
    eulers_init_error = []; Ts_init_error = [];
    pre_judge = []; q_flag = [];
    % for idx = 1:1 %num_img 13 29
    start_id = 37; % 44, 36 11
    idx = start_id;
    num_retry = 0;
    while idx <= num_img
    % for idx = start_id:num_img
        i = img_id(idx);
        imgID = num2str(imgIDs(i, :));
       
        GT_fn = strcat(data_path, 'GT_RT_img', imgID, '.mat');
        results_ransac_modified_fn = strcat(results_ransac_modified_root, 'ransac_modified_RT_img', imgID, '.mat');
        PnL_pts_fn = strcat(data_path, 'correspondingLines_img', imgID, '.mat');
        
        if isfile(PnL_pts_fn)
            close all
            roadnetwork = readtable(roadnetwork_fn); 
            roads.p1_3d = [roadnetwork.start_x'; roadnetwork.start_y'; roadnetwork.start_z']; roads.p2_3d = [roadnetwork.end_x'; roadnetwork.end_y'; roadnetwork.end_z'];
            disp(['Image ID: ', imgID]);
            [p1,p2,p1_BA,p2_BA,p1_3d,p2_3d] = loadRawData(PnL_pts_fn);
            pnl.p1 = p1; pnl.p2 = p2; pnl.p1_BA = p1_BA; pnl.p2_BA = p2_BA; pnl.p1_3d = p1_3d; pnl.p2_3d = p2_3d; % pnl.p1n = p1n; pnl.p2n=p2n;
    
            if size(imgID, 2) == 3
                img_fn = strcat(img_root, '20210411_zh4_Flight_01_00', imgID, '.JPG');
            elseif size(imgID, 2) <= 2
                img_fn = strcat(img_root, '20210411_zh4_Flight_01_000', imgID, '.JPG');
            end
            img = loadIMG(img_fn); img_gray = im2gray(img);
            %% add noise
    
            % s = rng; rng(s); rotation_noise = normrnd(0, rot_noise_std, [1,3]); 
            % s1 = rng; rng(s1); transla_noise = normrnd(0, trsl_noise_std, [1,3]);
            % save("rotation_noise3.mat", "rotation_noise"); save("translation_noise3.mat", "transla_noise");
            % load("translation_noise2.mat"); load("rotation_noise2.mat");
            % load("translation_noise1.mat"); load("rotation_noise1.mat");
            rotation_noise = [rot_noise_std,rot_noise_std,rot_noise_std] .* (randi([0,1],1,3)-0.5)*2; 
            transla_noise = [trsl_noise_std,trsl_noise_std,trsl_noise_std] .* (randi([0,1],1,3)-0.5)*2;
            % load("translation_noise.mat"); load("rotation_noise.mat");
            rotation_noise = [-8, -8, -8];
            transla_noise = [8, 8, -8];

            angles_true = angles_true_highest(i, :); translations_true = translations_true_highest(i, :);
            [R_w2c_true, T_w2c_true] = RT_to_RTw2c(eul2rotm(deg2rad(angles_true), "XYZ"), translations_true');
            P_true_no_noise = cameraProjection(intrinsics, rigidtform3d(R_w2c_true, T_w2c_true));
            roads_p1_reproj_true = P_true_no_noise*[roads.p1_3d; ones(1, length(roads.p1_3d))]; roads_p1_reproj_true = roads_p1_reproj_true./roads_p1_reproj_true(3,:); pnl1_p1_reproj_true = roads_p1_reproj_true(1:2,:);
            roads_p2_reproj_true = P_true_no_noise*[roads.p2_3d; ones(1, length(roads.p2_3d))]; roads_p2_reproj_true = roads_p2_reproj_true./roads_p2_reproj_true(3,:); pnl1_p2_reproj_true = roads_p2_reproj_true(1:2,:);
    
            filter_x = (pnl1_p1_reproj_true(1,:)<0 | pnl1_p1_reproj_true(1,:)>6000) & (pnl1_p2_reproj_true(1,:)<0 | pnl1_p2_reproj_true(1,:)>6000);
            filter_y = (pnl1_p1_reproj_true(2,:)<0 | pnl1_p1_reproj_true(2,:)>4000) & (pnl1_p2_reproj_true(2,:)<0 | pnl1_p2_reproj_true(2,:)>4000);
            filter = filter_x | filter_y;
            tmp = find(~filter); 
            
            p1 = pnl1_p1_reproj_true(:, tmp); p2 = pnl1_p2_reproj_true(:, tmp);
            pnl.p1 = p1; pnl.p2 = p2;

            % disp(angles_true(i, :)); disp(translations_true(i, :));
            % disp(rotation_noise); disp(transla_noise);
            angles_true_noised = angles_true_highest(i, :) + rotation_noise; translations_true_noised = translations_true_highest(i, :) + transla_noise;
            [R_w2c_true, T_w2c_true] = RT_to_RTw2c(eul2rotm(deg2rad(angles_true_noised), "XYZ"), translations_true_noised');
            P_true = cameraProjection(intrinsics, rigidtform3d(R_w2c_true, T_w2c_true));
            % pnl1_p1_reproj_true = P_true*[pnl.p1_3d; ones(1, length(pnl.p1_3d))]; pnl1_p1_reproj_true = pnl1_p1_reproj_true./pnl1_p1_reproj_true(3,:); pnl1_p1_reproj_true = pnl1_p1_reproj_true(1:2,:);
            % pnl1_p2_reproj_true = P_true*[pnl.p2_3d; ones(1, length(pnl.p2_3d))]; pnl1_p2_reproj_true = pnl1_p2_reproj_true./pnl1_p2_reproj_true(3,:); pnl1_p2_reproj_true = pnl1_p2_reproj_true(1:2,:);
    
            roads_p1_reproj_true = P_true*[roads.p1_3d; ones(1, length(roads.p1_3d))]; roads_p1_reproj_true = roads_p1_reproj_true./roads_p1_reproj_true(3,:); pnl1_p1_reproj_true = roads_p1_reproj_true(1:2,:);
            roads_p2_reproj_true = P_true*[roads.p2_3d; ones(1, length(roads.p2_3d))]; roads_p2_reproj_true = roads_p2_reproj_true./roads_p2_reproj_true(3,:); pnl1_p2_reproj_true = roads_p2_reproj_true(1:2,:);
    
            filter_x = (pnl1_p1_reproj_true(1,:)<0 | pnl1_p1_reproj_true(1,:)>6000) & (pnl1_p2_reproj_true(1,:)<0 | pnl1_p2_reproj_true(1,:)>6000);
            filter_y = (pnl1_p1_reproj_true(2,:)<0 | pnl1_p1_reproj_true(2,:)>4000) & (pnl1_p2_reproj_true(2,:)<0 | pnl1_p2_reproj_true(2,:)>4000);
            filter = filter_x | filter_y;
            tmp = find(~filter); 
            
            buffer = 2000;
            filter_x = (pnl1_p1_reproj_true(1,:)<0-buffer | pnl1_p1_reproj_true(1,:)>6000+buffer) & (pnl1_p2_reproj_true(1,:)<0-buffer | pnl1_p2_reproj_true(1,:)>6000+buffer);
            filter_y = (pnl1_p1_reproj_true(2,:)<0-buffer | pnl1_p1_reproj_true(2,:)>4000+buffer) & (pnl1_p2_reproj_true(2,:)<0-buffer | pnl1_p2_reproj_true(2,:)>4000+buffer);
            filter = filter_x | filter_y;
            tmp1 = find(~filter);
            %%
            [R_w2c_true, T_w2c_true] = RT_to_RTw2c(eul2rotm(deg2rad(angles_true_medium(i, :)), "XYZ"), translations_true_medium(i, :)');
            P_true = cameraProjection(intrinsics, rigidtform3d(R_w2c_true, T_w2c_true));
            roads_p1_reproj_true = P_true*[roads.p1_3d; ones(1, length(roads.p1_3d))]; roads_p1_reproj_true = roads_p1_reproj_true./roads_p1_reproj_true(3,:); pnl1_p1_reproj_true_med = roads_p1_reproj_true(1:2,:);
            roads_p2_reproj_true = P_true*[roads.p2_3d; ones(1, length(roads.p2_3d))]; roads_p2_reproj_true = roads_p2_reproj_true./roads_p2_reproj_true(3,:); pnl1_p2_reproj_true_med = roads_p2_reproj_true(1:2,:);
            filter_x = (pnl1_p1_reproj_true_med(1,:)<-1000 | pnl1_p1_reproj_true_med(1,:)>7000) & (pnl1_p2_reproj_true_med(1,:)<-1000 | pnl1_p2_reproj_true_med(1,:)>7000);
            filter_y = (pnl1_p1_reproj_true_med(2,:)<-1000 | pnl1_p1_reproj_true_med(2,:)>5000) & (pnl1_p2_reproj_true_med(2,:)<-1000 | pnl1_p2_reproj_true_med(2,:)>5000);
            filter = filter_x | filter_y; tmp1_med = find(~filter);
            pnl1_p1_reproj_true_med = pnl1_p1_reproj_true_med(:, tmp1_med); pnl1_p2_reproj_true_med = pnl1_p2_reproj_true_med(:, tmp1_med);


            [R_w2c_true, T_w2c_true] = RT_to_RTw2c(eul2rotm(deg2rad(angles_true_low(i, :)), "XYZ"), translations_true_low(i, :)');
            P_true = cameraProjection(intrinsics, rigidtform3d(R_w2c_true, T_w2c_true));
            roads_p1_reproj_true = P_true*[roads.p1_3d; ones(1, length(roads.p1_3d))]; roads_p1_reproj_true = roads_p1_reproj_true./roads_p1_reproj_true(3,:); pnl1_p1_reproj_true_low = roads_p1_reproj_true(1:2,:);
            roads_p2_reproj_true = P_true*[roads.p2_3d; ones(1, length(roads.p2_3d))]; roads_p2_reproj_true = roads_p2_reproj_true./roads_p2_reproj_true(3,:); pnl1_p2_reproj_true_low = roads_p2_reproj_true(1:2,:);
            filter_x = (pnl1_p1_reproj_true_low(1,:)<-1000 | pnl1_p1_reproj_true_low(1,:)>7000) & (pnl1_p2_reproj_true_low(1,:)<-1000 | pnl1_p2_reproj_true_low(1,:)>7000);
            filter_y = (pnl1_p1_reproj_true_low(2,:)<-1000 | pnl1_p1_reproj_true_low(2,:)>5000) & (pnl1_p2_reproj_true_low(2,:)<-1000 | pnl1_p2_reproj_true_low(2,:)>5000);
            filter = filter_x | filter_y; tmp1_low = find(~filter);
            pnl1_p1_reproj_true_low = pnl1_p1_reproj_true_low(:, tmp1_low); pnl1_p2_reproj_true_low = pnl1_p2_reproj_true_low(:, tmp1_low);
            %%
            % if length(tmp)<length(p1)
            %     num_offset = length(p1) - length(tmp);
            %     tmp = [tmp, tmp(1)*ones(1, num_offset)];
            % elseif length(tmp)>length(p1)
            %     num_offset = length(tmp) - length(p1);
            %     tmp = tmp(1:length(p1));
            % end
            % % p1 = p1(:, ~filter);
            % % p2 = p2(:, ~filter);
            % p1_BA = p1_BA(:, ~filter);
            % p2_BA = p2_BA(:, ~filter);
            % p1_3d = p1_3d(:, ~filter);
            % p2_3d = p2_3d(:, ~filter);
            % pnl1_p1_reproj_true = pnl1_p1_reproj_true(:, ~filter);
            % pnl1_p2_reproj_true = pnl1_p2_reproj_true(:, ~filter);
            
            % p1_BA(:, filter) = p1_BA(:, tmp); p2_BA(:, filter) = p2_BA(:, tmp);
            % p1_3d(:, filter) = p1_3d(:, tmp); p2_3d(:, filter) = p2_3d(:, tmp);
            pnl1_p1_reproj_true = pnl1_p1_reproj_true(:, tmp1); pnl1_p2_reproj_true = pnl1_p2_reproj_true(:, tmp1);
            p1_3d = roads.p1_3d(:, tmp1); p2_3d = roads.p2_3d(:, tmp1);

            % p_3d = [pnl.p1_3d', pnl.p2_3d']; p_3d = unique(p_3d, 'rows');
            % p1_3d = p_3d(:, 1:3)'; p2_3d = p_3d(:, 4:6)';
            
            colors = {"#2db4b2",  "#e74b91", "#edb320", "#DC2835", "#78bd5b", "#918ac2"};

            % figure; imshow(img); hold on
            % 
            % for id=1:length(p1)
            %     plot([p1(1,id),p2(1,id)],[p1(2,id),p2(2,id)],'color', colors{6}, 'LineWidth',4);
            % end
            % % for j=1:length(p1_BA)
            % %     plot([pnl.p1_BA(1,j),pnl.p2_BA(1,j)],[pnl.p1_BA(2,j),pnl.p2_BA(2,j)],'color', colors{5},'LineWidth',7);
            % % end
            % % for id=1:length(pnl1_p1_reproj_true)
            % %     plot([pnl1_p1_reproj_true(1,id),pnl1_p2_reproj_true(1,id)],[pnl1_p1_reproj_true(2,id),pnl1_p2_reproj_true(2,id)], 'color', colors{2}, 'LineWidth',7);
            % % end
            % for id=1:length(pnl1_p1_reproj_true)
            %     plot([pnl1_p1_reproj_true(1,id),pnl1_p2_reproj_true(1,id)],[pnl1_p1_reproj_true(2,id),pnl1_p2_reproj_true(2,id)], 'color', 'b', 'LineWidth',7);
            % end
            % for id=1:length(pnl1_p1_reproj_true_med)
            %     plot([pnl1_p1_reproj_true_med(1,id),pnl1_p2_reproj_true_med(1,id)],[pnl1_p1_reproj_true_med(2,id),pnl1_p2_reproj_true_med(2,id)], 'color', 'g', 'LineWidth',5);
            % end
            % for id=1:length(pnl1_p1_reproj_true_low)
            %     plot([pnl1_p1_reproj_true_low(1,id),pnl1_p2_reproj_true_low(1,id)],[pnl1_p1_reproj_true_low(2,id),pnl1_p2_reproj_true_low(2,id)], 'color', 'r', 'LineWidth',3);
            % end
            % % xlim auto
            % % ylim auto
            % 
            % hold off
            % fig = gcf;
            % folder = strcat('./results/Zurich/inputs/noise_rot_',num2str(rot_noise_std),'_trsl_',num2str(trsl_noise_std));
            % if ~exist(folder, 'dir')
            %     mkdir(folder)
            % end
            % exportgraphics(fig, ...
            %     strcat(folder,'/20210411_zh4_Flight_01_000', imgID, '_inputs_', string(i),'.png'),'Resolution',300);
            % close gcf
    
            % p12_out = get_pre_judge(p1, p2);
            % p12_3d_out = get_pre_judge(p1_3d(1:2,:), p2_3d(1:2,:));
    
            % % disp([p12_out, p12_3d_out]);
            % % disp(' ');
            % pre_judge(i, :) = [p12_out, p12_3d_out];
            % out = round([p12_out; p12_3d_out]);
            % if ( min(out(:,1)) >= 3 ) && ( min(out(:,2)) > 5 ) && ( out(1,3) > 500 ) && ( out(2,3) > 10 ) && ( min(out(:,4)) > 2 ) 
            %     q_flag(i, 1) = 1;
            % else
            %     q_flag(i, 1) = 0;
            % end
            
    
            pts2D_p1_raw = double(p1);
            pts2D_p2_raw = double(p2);
            line_width_pix = vecnorm(pts2D_p2_raw - pts2D_p1_raw);
        
            pts2D_p1_raw_BA = double(p1_BA);
            pts2D_p2_raw_BA = double(p2_BA);
        
            pts3D_p1 = double(p1_3d);
            pts3D_p2 = double(p2_3d);
            line_width_3d_meters = vecnorm(pts3D_p2 - pts3D_p1);
        
            % GSD = getGSD(pts2D_p1_raw, pts2D_p2_raw, pts3D_p1, pts3D_p2);
        
            pts2D_p1 = pts2D_p1_raw;
            pts2D_p2 = pts2D_p2_raw;
        
            method_idx = 1;
        %% give IOP and normalize
            pts2D_p1n = zeros(size(pts2D_p1));
            pts2D_p2n = zeros(size(pts2D_p2));
        
            pts2D_p1n(1, :) = (pts2D_p1(1, :) - cx) / f;
            pts2D_p1n(2, :) = (4000-pts2D_p1(2, :) - cy) / f;
            pts2D_p2n(1, :) = (pts2D_p2(1, :) - cx) / f;
            pts2D_p2n(2, :) = (4000-pts2D_p2(2, :) - cy) / f;
            pnl.p1n = pts2D_p1n; pnl.p2n=pts2D_p2n;
        
            pts2D_p1_BA_n = zeros(size(pts2D_p1_raw_BA));
            pts2D_p2_BA_n = zeros(size(pts2D_p2_raw_BA));
            pts2D_p1_BA_n(1, :) = (pts2D_p1_raw_BA(1, :) - cx) / f;
            pts2D_p1_BA_n(2, :) = (pts2D_p1_raw_BA(2, :) - cy) / f;
            pts2D_p2_BA_n(1, :) = (pts2D_p2_raw_BA(1, :) - cx) / f;
            pts2D_p2_BA_n(2, :) = (pts2D_p2_raw_BA(2, :) - cy) / f;
        %     normalize
            pts3D_Tnorm = min(pts3D_p1');
            pts3D_Tnorm = 0;
            pts3D_p1_norm = pts3D_p1 - pts3D_Tnorm';
            pts3D_p2_norm = pts3D_p2 - pts3D_Tnorm';
            pts3D_Snorm = 1;     
        %% 
            
            % % [p1_3d_matched, p2_3d_matched] = matching(img, pts2D_p1, pts2D_p2, pnl1_p1_reproj_true, pnl1_p2_reproj_true);
            % [R_p3l, T_p3l, Error] = RANSAC_p3l_unknown(img, pts2D_p1, pts2D_p2, pts3D_p1_norm, pts3D_p2_norm, cx, cy, f);
            % res_T = -R_p3l' * T_p3l + pts3D_Tnorm';
            % res_R = R_p3l';
            % angles_ransac = rad2deg(rotm2eul(res_R, 'XYZ'));
            % disp('Initial guess from ransacP3L for refinement:')
            % disp('angle:'); disp(angles_ransac);
            % disp('T:'); disp(res_T.');
            % R_w2c = R_p3l; T_w2c = T_p3l;
            % tform1 = rigidtform3d(R_w2c, T_w2c); P_w2c_ransac = cameraProjection(intrinsics, tform1);
            % p1_reproj = P_w2c_ransac*[p1_3d;ones(1,length(p1_3d))]; p1_reproj = p1_reproj./p1_reproj(3,:); pts2D_p1_reproj_RANSAC = p1_reproj(1:2,:);
            % p2_reproj = P_w2c_ransac*[p2_3d;ones(1,length(p2_3d))]; p2_reproj = p2_reproj./p2_reproj(3,:); pts2D_p2_reproj_RANSAC = p2_reproj(1:2,:);
            % 
            % % T_output = -R_p3l'*(T_p3l-pts3D_Tnorm');
            % % [pts2D_p1_reproj_RANSAC, pts2D_p2_reproj_RANSAC] = reproject2img(pts3D_p1_norm, pts3D_p2_norm, R_p3l, T_output, cx, cy, f);
            % 
            % % colors = {"#2db4b2",  "#e74b91", "#edb320", "#DC2835", "#78bd5b", "#918ac2"};
            % figure; imshow(img); hold on; linewid = 7;
            % for j=1:length(pnl.p1)
            %     plot([pnl.p1(1,j),pnl.p2(1,j)],[pnl.p1(2,j),pnl.p2(2,j)],'color', colors{6},'LineWidth',linewid);
            %     plot([pnl.p1_BA(1,j),pnl.p2_BA(1,j)],[pnl.p1_BA(2,j),pnl.p2_BA(2,j)],'color', colors{5},'LineWidth',linewid);
            %     % plot([pts2D_p1_reproj_RANSAC(1,j),pts2D_p2_reproj_RANSAC(1,j)],[4000-pts2D_p1_reproj_RANSAC(2,j),4000-pts2D_p2_reproj_RANSAC(2,j)],'color', colors{3},'LineWidth',linewid);
            % end
            % for j=1:length(pts2D_p1_reproj_RANSAC)
            %     plot([pts2D_p1_reproj_RANSAC(1,j),pts2D_p2_reproj_RANSAC(1,j)],[4000-pts2D_p1_reproj_RANSAC(2,j),4000-pts2D_p2_reproj_RANSAC(2,j)],'color', colors{3},'LineWidth',linewid);
            % end
            % % lg = legend('Extracted image road segments','Road projection with ground truth','Road projection with RANSAC3');
            % % lg.FontName = 'Times New Roman';
            % % lg.FontSize = 40;
            % hold off
    
            [cluster_ids, clustered_points] = getClusters(pts2D_p1n, pts2D_p2n,pts2D_p1n, pts2D_p2n,pts2D_p1n, pts2D_p2n, [0.1, 0.3], [8, 3]);
            unique_cluster_id = unique(cluster_ids);
            [angles_p1_p2, ~, ~] = getAngle(pts2D_p1, pts2D_p2);
            %% 
            eops_init = [angles_true_noised, translations_true_noised];
            % [euler, T, minError] = optimize_unknown_sequential(img, pts2D_p1, pts2D_p2, pts3D_p1_norm, pts3D_p2_norm, cx, cy, f, eops_init);
            [euler, T, indices_road_projections, minError] = optimize_unknown(img, pts2D_p1, pts2D_p2, pts3D_p1_norm, pts3D_p2_norm, cx, cy, f, eops_init, 300, lambda);
            if minError > 300 && num_retry < -1
                num_retry = num_retry + 1;
                continue
            else
                num_retry = 0;
                idx = idx + 1;
                norm_offXYZ = [translations_true_highest(i, 1), translations_true_highest(i, 2), translations_true_highest(i, 3)];
                norm_offXYZ = translations_true_noised;
                disp('Solved results:')
                disp([euler, T'-norm_offXYZ]);
                disp('True:')
                disp([angles_true_highest(i, :), translations_true_highest(i, :)-norm_offXYZ]);
                disp('Initial Noised:')
                disp([angles_true_noised, translations_true_noised-norm_offXYZ]);
                disp('Added Noise:')
                disp([rotation_noise, transla_noise]);
                disp('Offset of Solution highest:')
                disp([euler, T']-[angles_true_highest(i, :), translations_true_highest(i, :)]);
                disp('Offset of Solution highest:')
                disp([sum(abs(euler-angles_true_highest(i, :))), sum(abs(T'-translations_true_highest(i, :)))]);
                % disp('Offset of Solution low:')
                % disp([euler, T']-[angles_true_low(i, :), translations_true_low(i, :)]);
                % disp('Offset of Solution low:')
                % disp([sum(abs(euler-angles_true_low(i, :))), sum(abs(T'-translations_true_low(i, :)))]);
                % R_c2w = eul2rotm(deg2rad(eulers)); R_w2c = R_c2w';
                % T_w2c = -R_w2c * T;
                [R_w2c, T_w2c] = RT_to_RTw2c(eul2rotm(deg2rad(euler), "XYZ"), T);
                tform1 = rigidtform3d(R_w2c, T_w2c); P_w2c_ransac = cameraProjection(intrinsics, tform1);
                p1_reproj = P_w2c_ransac*[pts3D_p1_norm;ones(1,length(pts3D_p1_norm))]; p1_reproj = p1_reproj./p1_reproj(3,:); 
                p1_reproj = p1_reproj(1:2,:);
                p2_reproj = P_w2c_ransac*[pts3D_p2_norm;ones(1,length(pts3D_p2_norm))]; p2_reproj = p2_reproj./p2_reproj(3,:); 
                p2_reproj = p2_reproj(1:2,:);
    
                p1_reproj_ = p1_reproj(:, unique(indices_road_projections));
                p2_reproj_ = p2_reproj(:, unique(indices_road_projections));
    
                % folder_ = strcat('./results/Zurich/imgs_align_no_inital/images/noise_rot_',num2str(rot_noise_std),'_trsl_', num2str(trsl_noise_std));
                folder_ = strcat('./results_no_noise/Zurich/imgs_align_no_inital/images/noise_rot_',num2str(rot_noise_std),'_trsl_', num2str(trsl_noise_std));
                filename_ = strcat('/20210411_zh4_Flight_01_000', imgID, '_img_align_', string(i),'.png');
                plotResults(folder_, filename_, img, colors, pnl, pnl1_p1_reproj_true, pnl1_p2_reproj_true, p1_reproj, p2_reproj, p1_reproj_, p2_reproj_);
                close gcf
    
                %%
                q_flag(end+1, 1:2) = [length(unique_cluster_id), size(pts2D_p1n, 2)];
                % [res_eulers, res_T, f_value] = RANSAC_unknown(img, pts2D_p1, pts2D_p2, pts3D_p1_norm, pts3D_p2_norm, cx, cy, f);
                eulers_ref(end+1, :) = angles_true_highest(i,:); Ts_ref(end+1, :) = translations_true_highest(i, :);
                eulers(end+1, :) = euler; eulers_error(end+1, :) = euler - angles_true_highest(i,:);
                Ts(end+1, :) = T'; Ts_error(end+1, :) = T' - translations_true_highest(i, :);
                f_values(end+1, :) = minError;
                eulers_init(end+1, :) = angles_true_noised; eulers_init_error(end+1, :) = angles_true_noised - angles_true_highest(i,:);
                Ts_init(end+1, :) = translations_true_noised; Ts_init_error(end+1, :) = translations_true_noised - translations_true_highest(i,:);
    
                p12_for_convex = [pts2D_p1'; pts2D_p2'];
                [p12_convex, area] = convhull(p12_for_convex);
                area_ratio(end+1, 1) = area/(6000*4000);
    
                img_file_ids(end+1, 1) = str2num(imgID);


                % fn = strcat('./results/Zurich/imgs_align_no_inital/results_noise_rot_',num2str(rot_noise_std),'_trsl_',num2str(trsl_noise_std),'.xls');
                fn = strcat('./results_no_noise/Zurich/imgs_align_no_inital/results_noise_rot_',num2str(rot_noise_std),'_trsl_',num2str(trsl_noise_std),'.xls');
                T_ = array2table([str2num(imgID),angles_true_highest(i,:),translations_true_highest(i, :)],'VariableNames', ...
                    {'img_file_ids','omega_ref','phi_ref','kappa_ref','X_ref','Y_ref','Z_ref'});
                writetable(T_, fn, 'Sheet', 'EOPs_true', 'WriteMode','append');
            
                T_ = array2table([str2num(imgID), length(unique_cluster_id), size(pts2D_p1n, 2), area/(6000*4000), minError, ...
                    euler, T', euler - angles_true_highest(i,:), T' - translations_true_highest(i, :), ...
                    sum(abs(euler - angles_true_highest(i,:))), ...
                    sum(abs(T' - translations_true_highest(i, :))), ...
                    sum(abs(T(1:2)' - translations_true_highest(i, 1:2)))], ...
                    'VariableNames',{'img_file_ids','num_clusters','num_img_lines','area_ratio','f_values', ...
                    'omega','phi','kappa', 'X','Y','Z', ...
                    'omega_err','phi_err','kappa_err', 'X_err','Y_err','Z_err', ...
                    'rota_sum', 'transl_sum', 'transl_sum_no_Z'});
                writetable(T_, fn, 'Sheet', 'solved_results', 'WriteMode','append');
            
                T_ = array2table([str2num(imgID),angles_true_noised,translations_true_noised, ...
                    angles_true_noised - angles_true_highest(i,:),translations_true_noised - translations_true_highest(i,:)], ...
                    'VariableNames',{'img_file_ids', ...
                    'omega_init','phi_init','kappa_init', 'X_init','Y_init','Z_init', ...
                    'omega_init_err','phi_init_err','kappa_init_err', 'X_init_err','Y_init_err','Z_init_err'});
                writetable(T_, fn, 'Sheet', 'EOPs_init', 'WriteMode','append');
    
                % results.eulers = res_eulers;
                % results.T = res_T;
                % results.f_values = f_values;
                % results.q_flag = q_flag(i, 1);
                % results.pre_judge = pre_judge(i, :);
                % save(strcat('./results/imgs_kappa_align/results/20210411_zh4_Flight_01_000', imgID, '_kappa_align_', string(i),'.mat'), 'results');
                %% 
                % matching_results = matching(img, pts2D_p1, pts2D_p2, p1_reproj, p2_reproj);
                % pnl_matched.p1 = pts2D_p1(:, matching_results.filter); pnl_matched.p2 = pts2D_p2(:, matching_results.filter);
                % pnl_matched.p1n = pnl.p1n(:, matching_results.filter); pnl_matched.p2n = pnl.p2n(:, matching_results.filter);
                % pnl_matched.p1_3d_matched = pts3D_p1_norm(:, matching_results.indices_road_projections); pnl_matched.p2_3d_matched = pts3D_p2_norm(:, matching_results.indices_road_projections); 
                % pnl_matched.p1_3d = pnl_matched.p1_3d_matched(:, matching_results.filter); pnl_matched.p2_3d = pnl_matched.p2_3d_matched(:, matching_results.filter); 
                % 
                % [euler_refined, T_refined] = refine_eops_single(img, pnl_matched, euler, T, intrinsics);
                % T_refined = T_refined + pts3D_Tnorm;
                % % [euler, T, loss_value, inliers_idx] = refine_euler_T(p1, p2, p1_3d, p2_3d, angles_ransac, T_pnl', cx, cy, f);
                % disp('Refined results'); disp([euler_refined, T_refined]);
                % disp('Offset of Solution:'); disp([euler_refined, T_refined]-[angles_true(i, :), translations_true(i, :)]);
                % 
                % [R_w2c, T_w2c] = RT_to_RTw2c(eul2rotm(deg2rad(euler_refined), "XYZ"), T_refined');
                % P1 = cameraProjection(intrinsics, rigidtform3d(R_w2c, T_w2c));
                % pnl1_p1_reproj = P1*[pnl_matched.p1_3d; ones(1, length(pnl_matched.p1_3d))]; pnl1_p1_reproj = pnl1_p1_reproj./pnl1_p1_reproj(3,:); pnl1_p1_reproj = pnl1_p1_reproj(1:2,:);
                % pnl1_p2_reproj = P1*[pnl_matched.p2_3d; ones(1, length(pnl_matched.p2_3d))]; pnl1_p2_reproj = pnl1_p2_reproj./pnl1_p2_reproj(3,:); pnl1_p2_reproj = pnl1_p2_reproj(1:2,:);
                % 
                % % colors = {"#2db4b2",  "#e74b91", "#edb320", "#DC2835", "#78bd5b", "#918ac2"};
                % figure; imshow(img); hold on; linewid = 7;
                % j=1;
                % plot([pnl_matched.p1(1,j),pnl_matched.p2(1,j)],[pnl_matched.p1(2,j),pnl_matched.p2(2,j)],'color', colors{6},'LineWidth',linewid,'DisplayName','Extracted image road segments');
                % plot([pnl.p1_BA(1,j),pnl.p2_BA(1,j)],[pnl.p1_BA(2,j),pnl.p2_BA(2,j)],'color', colors{5},'LineWidth',linewid,'DisplayName','Road projection with ground truth');
                % plot([pnl1_p1_reproj(1,j),pnl1_p2_reproj(1,j)],[pnl1_p1_reproj(2,j),pnl1_p2_reproj(2,j)],'color', colors{2},'LineWidth',linewid,'DisplayName','Road projection with our method');
                % for j=1:length(pnl1_p1_reproj)
                %     plot([pnl_matched.p1(1,j),pnl_matched.p2(1,j)],[pnl_matched.p1(2,j),pnl_matched.p2(2,j)],'color', colors{6},'LineWidth',linewid);
                % end
                % for j=1:length(pnl.p1_BA)
                %     plot([pnl.p1_BA(1,j),pnl.p2_BA(1,j)],[pnl.p1_BA(2,j),pnl.p2_BA(2,j)],'color', colors{5},'LineWidth',linewid);
                % end
                % for j=1:length(pnl1_p1_reproj)
                %     plot([pnl1_p1_reproj(1,j),pnl1_p2_reproj(1,j)],[pnl1_p1_reproj(2,j),pnl1_p2_reproj(2,j)],'color', colors{2},'LineWidth',linewid);
                % end
                % hold off

            end
        else
            % eulers(i, :) = [nan, nan, nan];
            % Ts(i, :) = [nan, nan, nan];
            % f_values(i, :) = nan;
            % eulers_init(i, :) = [nan, nan, nan];
            % Ts_init(i, :) = [nan, nan, nan];
            % q_flag(i, 1) = nan;
            % pre_judge(i, :) = [nan,nan,nan,nan,nan,nan,nan,nan];
            % area_ratio(i, 1) = nan;
            idx = idx + 1;
            continue
        end
    end
    % eulers(:,3) = sign(eulers(:,3)) .* (180 - abs(eulers(:,3)));
    % eulers_error = eulers - angles_true;
    % Ts_error = Ts - translations_true;
    % 
    % q_flag_= q_flag;
    % q_flag_(pre_judge(:,2)<10 | pre_judge(:,4)<10,1) = 0;
    % eulers_ = eulers;
    % 
    % confident_idx = find(q_flag_ == 1);
    % previous_confident_kappa = nan;
    % next_confident_kappa = nan;
    % for i=1:size(eulers_, 1)
    %     if isnan(q_flag(i))
    %         continue
    %     else
    %         dist = abs(i-confident_idx);
    %         [~, I] = min(dist);
    %         reference_kappa = eulers_(confident_idx(I), 3);
    %         if abs(reference_kappa - eulers_(i, 3)) <= 25
    %             continue
    %         else
    %             eulers_(i, 3) = reference_kappa;
    %         end
    % 
    %     end
    % end
    % eulers_error_ = eulers_ - angles_true;
    
    % % writematrix(error_matrix, 'RANSAC_P3L_error_matrix.csv');
    % writematrix(eulers_error, './results/imgs_kappa_align/UnknownCorresp_kappa_error.csv');
    % writematrix(Ts_error, './results/imgs_kappa_align/UnknownCorresp_XY_error.csv');
    % writematrix(eulers, './results/imgs_kappa_align/UnknownCorresp_kappa.csv');
    % writematrix(angles_true, './results/imgs_kappa_align/UnknownCorresp_angles_true.csv');
    % writematrix(pre_judge, './results/imgs_kappa_align/UnknownCorresp_pre_judge.csv');
    % writematrix(q_flag, './results/imgs_kappa_align/UnknownCorresp_q_flag.csv');
    % writematrix(f_values, './results/imgs_kappa_align/UnknownCorresp_f_values.csv');
    
    fn = strcat('./results/Zurich/imgs_align_no_inital/results_noise_rot_',num2str(rot_noise_std),'_trsl_',num2str(trsl_noise_std),'.xls');
    % T = array2table([img_file_ids,q_flag], 'VariableNames',{'img_file_ids','num_clusters'}); writetable(T, fn, 'Sheet', 'num_clusters');
    T = array2table([img_file_ids,eulers_ref,Ts_ref],'VariableNames', ...
        {'img_file_ids','omega_ref','phi_ref','kappa_ref','X_ref','Y_ref','Z_ref'});
    writetable(T, fn, 'Sheet', 'EOPs_true');

    T = array2table([img_file_ids, q_flag, area_ratio, f_values, eulers, Ts, eulers_error, Ts_error, ...
        abs(eulers_error(:,1))+abs(eulers_error(:,2))+abs(eulers_error(:,3)), ...
        abs(Ts_error(:,1))+abs(Ts_error(:,2))+abs(Ts_error(:,3)), ...
        abs(Ts_error(:,1))+abs(Ts_error(:,2))], ...
        'VariableNames',{'img_file_ids','num_clusters','num_img_lines','area_ratio','f_values', ...
        'omega','phi','kappa', 'X','Y','Z', ...
        'omega_err','phi_err','kappa_err', 'X_err','Y_err','Z_err', ...
        'rota_sum', 'transl_sum', 'transl_sum_no_Z'});
    writetable(T, fn, 'Sheet', 'solved_results');

    T = array2table([img_file_ids,eulers_init,Ts_init,eulers_init_error,Ts_init_error], ...
        'VariableNames',{'img_file_ids', ...
        'omega_init','phi_init','kappa_init', 'X_init','Y_init','Z_init', ...
        'omega_init_err','phi_init_err','kappa_init_err', 'X_init_err','Y_init_err','Z_init_err'});
    writetable(T, fn, 'Sheet', 'EOPs_init');

    end

end
end

function plotResults(folder, filename, img, colors, pnl, pnl1_p1_reproj_true, pnl1_p2_reproj_true, p1_reproj, p2_reproj, p1_reproj_, p2_reproj_)
    figure; tiledlayout(1, 4, "TileSpacing", "tight");
    nexttile; imshow(img); hold on; linewid = 7;
    for j=1:length(pnl.p1)
        plot([pnl.p1(1,j),pnl.p2(1,j)],[pnl.p1(2,j),pnl.p2(2,j)],'color', colors{6},'LineWidth',4);
    end

    nexttile; hold on
    for j=1:length(pnl.p1)
        plot([pnl.p1(1,j),pnl.p2(1,j)],[4000-pnl.p1(2,j),4000-pnl.p2(2,j)],'color', colors{6},'LineWidth',3);
    end
    axis equal; xlim([0 6000]); ylim([0 4000]); set(gca,'XColor', 'none','YColor','none')
    
    nexttile; 
    imshow(img); hold on;
    % hold on
    % for j=1:length(pnl.p1)
    %     plot([pnl.p1(1,j),pnl.p2(1,j)],[4000-pnl.p1(2,j),4000-pnl.p2(2,j)],'color', colors{6},'LineWidth',3);
    % end
    for id=1:length(pnl1_p1_reproj_true)
        plot([pnl1_p1_reproj_true(1,id),pnl1_p2_reproj_true(1,id)],[pnl1_p1_reproj_true(2,id),pnl1_p2_reproj_true(2,id)], 'color', colors{2}, 'LineWidth',4);
    end
    axis equal; xlim([-2000 8000]); ylim([-2000 6000]); set(gca,'XColor', 'none','YColor','none')
    
    nexttile; 
    imshow(img); hold on;
    % hold on
    % for j=1:length(pnl.p1)
    %     plot([pnl.p1(1,j),pnl.p2(1,j)],[4000-pnl.p1(2,j),4000-pnl.p2(2,j)],'color', colors{6},'LineWidth',3);
    % end
    for j=1:length(p1_reproj)
        plot([p1_reproj(1,j),p2_reproj(1,j)],[p1_reproj(2,j),p2_reproj(2,j)],'color', colors{3},'LineWidth',4);
    end
    % for id=1:length(p1_reproj_)
    %     plot([p1_reproj_(1,id),p2_reproj_(1,id)],[4000-p1_reproj_(2,id),4000-p2_reproj_(2,id)], 'color', colors{1}, 'LineWidth',3);
    % end
    axis equal; xlim([-2000 8000]); ylim([-2000 6000]); set(gca,'XColor', 'none','YColor','none')
    hold off
    fig = gcf;
    fig.Position=[-10, -10,2400, 600];
    set(findall(gcf,'-property','FontSize'),'FontSize',15)
    
    % figure; imshow(img); hold on; linewid = 7;
    % for j=1:length(pnl.p1)
    %     plot([pnl.p1(1,j),pnl.p2(1,j)],[pnl.p1(2,j),pnl.p2(2,j)],'color', colors{6},'LineWidth',4);
    %     % plot([pnl.p1_BA(1,j),pnl.p2_BA(1,j)],[pnl.p1_BA(2,j),pnl.p2_BA(2,j)],'color', colors{5},'LineWidth',linewid);
    %     % plot([pts2D_p1_reproj_RANSAC(1,j),pts2D_p2_reproj_RANSAC(1,j)],[4000-pts2D_p1_reproj_RANSAC(2,j),4000-pts2D_p2_reproj_RANSAC(2,j)],'color', colors{3},'LineWidth',linewid);
    % end
    % 
    % for id=1:length(pnl1_p1_reproj_true)
    %     plot([pnl1_p1_reproj_true(1,id),pnl1_p2_reproj_true(1,id)],[pnl1_p1_reproj_true(2,id),pnl1_p2_reproj_true(2,id)], 'color', colors{2}, 'LineWidth',4);
    % end
    % 
    % for j=1:length(p1_reproj)
    %     plot([p1_reproj(1,j),p2_reproj(1,j)],[p1_reproj(2,j),p2_reproj(2,j)],'color', colors{3},'LineWidth',linewid);
    % end
    % 
    % for id=1:length(p1_reproj_)
    %     plot([p1_reproj_(1,id),p2_reproj_(1,id)],[p1_reproj_(2,id),p2_reproj_(2,id)], 'color', colors{1}, 'LineWidth',3);
    % end
    % xlim([-2000 8000])
    % ylim([-2000 6000])
    % % lg = legend('Extracted image road segments','Road projection with ground truth','Road projection with RANSAC3');
    % % lg.FontName = 'Times New Roman';
    % % lg.FontSize = 40;
    % hold off
    % fig = gcf;
    % folder = strcat('./results/Zurich/imgs_align_no_inital/images/noise_rot_',num2str(rot_noise_std),'_trsl_', num2str(trsl_noise_std));
    if ~exist(folder, 'dir')
        mkdir(folder)
    end
    exportgraphics(fig, strcat(folder,filename),'Resolution',300);
end

function [angles_true, translations_true] = getEOPs(eops_fn)
    % eops_fn = strcat(data_root, 'EOP_highest.csv');
    eops_table = readtable(eops_fn);
    translation_eop = eops_table(:,16:18);
    translation_eop = table2array(translation_eop);
    rotation_eop = eops_table(:,19:21);
    rotation_eop = table2array(rotation_eop);
    EOP_ID_ = eops_table(:,1); EOP_ID_ = table2array(EOP_ID_); EOP_ID = [];
    for i=1:length(EOP_ID_)
        ID = EOP_ID_{i}; ID = split(ID, '.'); ID = ID{1}(24:28);
        EOP_ID(i,1) = str2num(ID);
    end
    
    num_img = size(EOP_ID,1); 
    total_id = 1:1:num_img; imgIDs=[];
    for i=1:(num_img)
        % imgIDs(i,1) = EOP_ID(i+8);
        imgIDs(i,1) = EOP_ID(i);
    end
    
    angles_true = []; translations_true = [];
    for i=1:length(imgIDs)
        id = find(EOP_ID == (imgIDs(i,:)));
        angles_true(i, 1:3) = rotation_eop(id, :);
        translations_true(i, 1:3) = translation_eop(id, :);
    end
end







