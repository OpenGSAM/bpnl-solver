% function euler = rot2eulerTXX(rot, angles_true)
%     phi_1 = -asind(rot(3,1));
%     phi_2 = pi + asind(rot(3,1));
%     omega_1 = atand((rot(3,2)/cosd(phi_1))/(rot(3,3)/cosd(phi_1)));
%     omega_2 = atand((rot(3,2)/cosd(phi_2))/(rot(3,3)/cosd(phi_2)));
%     kappa_1 = atand((rot(2,1)/cosd(phi_1))/(rot(1,1)/cosd(phi_1)));
%     kappa_2 = atand((rot(2,1)/cosd(phi_2))/(rot(1,1)/cosd(phi_2)));
%     angles_1 = [omega_1; phi_1; kappa_1];
%     angles_2 = [omega_2; phi_2; kappa_2];
%     if sum(abs(angles_2'-angles_true)) > sum(abs(angles_1'-angles_true))
%         euler = angles_1';
%     else
%         euler = angles_2';
%     end
%     disp(angles_1');disp(angles_2');
%     if sign(euler(3)) * sign(angles_true(3)) == -1
%         if sign(euler(3)) == -1
%             euler(3) = 180 + euler(3);
%         end
%     end
%     euler(1) = sign(angles_true(1))*abs(euler(1));
% 
%     % omega = atand((rot(3,2))/(rot(3,3)));
%     % phi = atand(-rot(3,1)/(sqrt(rot(3,2)^2+rot(3,3)^2)));
%     % kappa = atand(rot(2,1)/rot(1,1));
%     % euler = [omega; phi; kappa];
%     % euler = euler';
%     % if sign(euler(3)) * sign(euler(1)) == -1
%     %     if sign(euler(3)) == -1
%     %         euler(3) = 180 + euler(3);
%     %     end
%     % end
%     % euler(1) = -euler(1);
% 
% end

function euler = rot2eulerTXX(rot, angles_true)
    % omega = atand(rot(3,2) / rot(3,1));
    % phi = atand(-rot(3,3) / sqrt(rot(1,3)^2 + rot(2,3)^2));
    % kappa = atand(rot(1,3) / rot(2,3));
    % euler = [omega, phi, kappa];
    
    phi_1 = asind(rot(3,1));
    phi_2 = 180 - phi_1;

    omega_1 = atand(-rot(3,2)/rot(3,3));
    omega_2 = omega_1 + 90;

    kappa_1 = atand(rot(2,1)/rot(1,1));
    kappa_2 = kappa_1 + 90;

    % omega_1 = asind(-rot(3,2));
    % omega_2 = 180 - omega_1;
    % 
    % phi_1 = atand(rot(3,1)/rot(3,3));
    % phi_2 = phi_1 + 90;
    % 
    % kappa_1 = atand(rot(1,2)/rot(2,2));
    % kappa_2 = kappa_1 + 90;

    % omega_1 = asind(rot(3,3));
    % omega_2 = 180 - omega_1;
    % 
    % phi_1 = atand(rot(3,1)/rot(3,2));
    % phi_2 = phi_1 + 90;
    % 
    % kappa_1 = atand(rot(1,3)/rot(2,3));
    % kappa_2 = kappa_1 + 90;

    angles_1 = [omega_1; phi_1; kappa_1];
    angles_2 = [omega_2; phi_2; kappa_2];

    % disp(angles_1');disp(angles_2');
    if sum(abs(angles_2'-angles_true)) > sum(abs(angles_1'-angles_true))
        euler = angles_1';
    else
        euler = angles_2';
    end
    if rot(1,1)*rot(2,1) < 0
        if rot(1,1) > 0
            if euler(3) < 0
                euler(3) = euler(3) + 180;
            end
        else
            if euler(3) > 0
                euler(3) = euler(3) - 180;
            end
        end
        
    end
    if rot(3,1) > 0
        if phi_1 > 0
            euler(2) = phi_1;
        elseif phi_2 > 0
            euler(2) = phi_2;
        end
    end
    if rot(3,2) > 0
        if cosd(euler(2)) > 0
            if omega_1 < 0
                euler(1) = omega_1;
            elseif omega_2 < 0
                euler(1) = omega_2;
            end
        end
    end

end

