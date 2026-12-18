function exportWarehouseModule(robotRBT, outputDir)
% MATLAB의 고정 상체를 R1에 연결할 URDF와 배터리 설정 예제를 만든다.
% 출력 폴더는 새로 생성한다. 예제 배터리 수치는 실제 사양에 맞게 바꾼다.
arguments
    robotRBT (1,1) rigidBodyTree
    outputDir (1,1) string
end
if isfolder(outputDir) || isfile(outputDir)
    error("새 출력 폴더를 지정하세요.")
end
for k = 1:robotRBT.NumBodies
    if ~strcmp(robotRBT.Bodies{k}.Joint.Type, "fixed")
        error("가동 관절이 있습니다. exportrobot으로 별도 출력한 뒤 --inspect로 확인하세요.")
    end
end
mkdir(outputDir)
exportrobot(robotRBT,OutputFileName=fullfile(outputDir, "upper.urdf"))
template = jsondecode(fileread(fullfile(fileparts(mfilename("fullpath")), "fleet.json")));
config.schema_version = 1;
config.robots.R1 = template.robots.R1;
config.robots.R1.upper_body = struct("format","urdf","file","upper.urdf", ...
                                    "mount_xyz_m",[0 0 0],"mount_quat_wxyz",[1 0 0 0]);
fid = fopen(fullfile(outputDir, "robots.json"), "w", "n", "UTF-8");
if fid < 0
    error("설정 파일을 만들 수 없습니다.")
end
cleanup = onCleanup(@() fclose(fid));
fprintf(fid, "%s\n", jsonencode(config,PrettyPrint=true));
end
