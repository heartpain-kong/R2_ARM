% =========================================================================
%  pieper_ik —— 六轴球腕机械臂解析逆解（Pieper 解耦：位置 → 腕部）
%  ---------------------------------------------------------------------
%  出处：pieper_DH.m 的 Pieper 球腕解耦推导（位置 θ1/θ2/θ3 由余弦定理
%        与平面二连杆闭式求出，姿态 θ4/θ5/θ6 由 R03^T·R 分解求出），
%        参数与符号按固件 User_File/algorithm/robot/ik/ik.cpp 的定稿修正：
%          · d4 = 226.5 mm（推导稿为 206.5）
%          · 末端工具长 d6 = 234 mm（74 + 160 合并为一段）
%          · α = [0 -90 0 -90 +90 -90]°，腕部三轴的符号按实际装配定义
%
%  与 ik.cpp 的对应关系：
%          · θ1 两个候选（肩左/肩右）+ θ3 两个候选（肘上/肘下）
%            + 腕部两个候选（q5 正负）= 最多 8 组解
%          · 逐组做关节限幅，再按“离参考角最近”选解（与固件一致）
%          · |sin q5| < 0.01 视为腕部奇异：q4/q6 沿用上一帧，避免跳变
%
%  用法：
%      q = pieper_ik(T_tgt, P, Lm, q_ref, q_min, q_max)
%      T_tgt : 4×4 目标位姿（末端工具坐标系，mm）
%      P     : 结构体，字段 alpha/a/d（6 个连杆）
%      Lm    : 工具长度 = P.d(6)
%      q_ref : 1×6 参考关节角（就近选解 + 奇异时沿用 q4/q6）
%      q_min/q_max : 1×6 关节限位
%  返回：1×6 关节角（rad）；不可达时返回 NaN
% =========================================================================
function q = pieper_ik(T_tgt, P, Lm, q_ref, qmin, qmax)

d1 = P.d(1);  a2 = P.a(3);  d4 = P.d(4);
q  = nan(1, 6);

p = T_tgt(1:3, 4);
R = T_tgt(1:3, 1:3);

% ---- 1. 由工具位姿反推腕心（球腕中心） ----
W = p - Lm * R(:, 3);

% ---- 2. θ1：肩左 / 肩右两个候选 ----
th1a = atan2(W(2), W(1));
cand = [];

for t1 = [th1a, wrap_to_pi(th1a + pi)]
    c1 = cos(t1);  s1 = sin(t1);

    % ---- 3. 投影到关节 1 的平面，余弦定理求 θ3 ----
    A = W(1)*c1 + W(2)*s1;
    B = W(3) - d1;
    tmp = (A^2 + B^2 - a2^2 - d4^2) / (2*a2*d4);
    if abs(tmp) > 1, continue; end            % 不可达
    s3 = -tmp;  c3p = sqrt(max(0, 1 - s3^2));

    % ---- 4. 肘上 / 肘下两个候选，平面二连杆求 θ2 ----
    for sg = [1 -1]
        c3  = sg * c3p;
        th3 = atan2(s3, c3);
        K1  = a2 - d4*s3;
        K2  = d4*c3;
        th2 = wrap_to_pi(atan2(-B, A) - atan2(K2, K1));

        c2 = cos(th2);  s2 = sin(th2);
        S23 = s2*c3 + c2*s3;
        C23 = c2*c3 - s2*s3;

        % ---- 5. R03 = Rz(θ1)·Rx(-90°)·Rz(θ2)·Rz(θ3) ----
        R03 = [c1*C23, -c1*S23, -s1;
               s1*C23, -s1*S23,  c1;
               -S23,   -C23,      0];

        % ---- 6. 腕部：R36 = R03^T · R，球腕三角分解 ----
        r13 = R03(:,1).' * R(:,3);
        r21 = R03(:,2).' * R(:,1);
        r22 = R03(:,2).' * R(:,2);
        r23 = R03(:,2).' * R(:,3);
        r33 = R03(:,3).' * R(:,3);

        c5 = max(-1, min(1, r23));
        s5 = sqrt(max(0, 1 - c5^2));

        if s5 > 0.01
            % 两组腕部解：q4/q5/q6 与 q4+π / -q5 / q6+π
            wrists = [atan2(r33, -r13),  atan2(s5, c5),  atan2(-r22, r21);
                      wrap_to_pi(atan2(r33, -r13) + pi), -atan2(s5, c5), ...
                      wrap_to_pi(atan2(-r22, r21) + pi)];
        else
            % 腕部奇异：q4 与 q6 简并，沿用上一帧解，保证连续
            wrists = [q_ref(4), atan2(s5, c5), q_ref(6)];
        end

        for k = 1:size(wrists, 1)
            cand(end+1, :) = wrap_to_pi([t1, th2, th3, wrists(k, :)]); %#ok<AGROW>
        end
    end
end

if isempty(cand), return; end

% ---- 7. 关节限幅 + 就近选解（与固件 ik.cpp 第 9 步一致） ----
cand = min(max(cand, qmin), qmax);
dist = sum(wrap_to_pi(cand - q_ref).^2, 2);
[~, idx] = min(dist);
q = cand(idx, :);
end

function a = wrap_to_pi(a)
a = mod(a + pi, 2*pi) - pi;
end
