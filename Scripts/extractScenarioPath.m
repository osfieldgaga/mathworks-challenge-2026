function scenarioPath = extractScenarioPath(scenario, name, ego, opts)
%EXTRACTSCENARIOPATH Get and save the driven path of a drivingScenario actor.
%   Written by Claude (Anthropic), December 2026.
%
%   scenarioPath = extractScenarioPath(scenario, name, ego) runs the scenario,
%   saves the path to Scenarios/<name>.mat, and returns it as a struct of
%   column vectors PathX, PathY, PathZ (m), PathYaw (rad, unwrapped) and
%   PathSpeed (m/s, negative when reversing).
%
%   The file is overwritten if you extract the same name again. If ego is
%   left out, the first actor in the scenario is used.
%
%   Options:
%     Frame    "Zup" (default): the native Driving Scenario Designer frame,
%              X forward, Y left, Z up.
%              "Zdown": X forward, Y right, Z down (Y, Z and yaw negated).
%     Spacing  Distance between path points in meters (default 0.5).
%     Folder   Where to save. Default: Scenarios in the project root, which is
%              the folder above the one holding this file (Scripts).
%
%   The path follows the vehicle's rear axle, which is the point that
%   drivingScenario reports by default.

arguments
    scenario (1,1) drivingScenario
    name (1,1) string {mustBeNonzeroLengthText}
    ego = scenario.Actors(1)
    opts.Frame (1,1) string {mustBeMember(opts.Frame, ["Zup","Zdown"])} = "Zup"
    opts.Spacing (1,1) double {mustBePositive} = 0.5
    opts.Folder (1,1) string = ""
end

if opts.Folder == ""
    opts.Folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), "Scenarios");
end

% Check the target file first, so another kind of .mat is never overwritten
file = fullfile(opts.Folder, regexprep(name, "\.mat$", "") + ".mat");
if isfile(file) && ~ismember("scenarioPath", who("-file", file))
    error("extractScenarioPath:fileInUse", ...
        "%s exists but was not made by this function. Use another name.", file);
end

restart(scenario);
rec = record(scenario);
restart(scenario);          % leave the scenario ready to use again

n   = numel(rec);
pos = zeros(n, 3);
yaw = zeros(n, 1);
spd = zeros(n, 1);
for k = 1:n
    poses = rec(k).ActorPoses;
    pose  = poses([poses.ActorID] == ego.ActorID);
    pos(k,:) = pose.Position;
    yaw(k)   = pose.Yaw;    % degrees
    vel      = pose.Velocity;
    spd(k)   = norm(vel);
    if vel(1)*cosd(pose.Yaw) + vel(2)*sind(pose.Yaw) < 0
        spd(k) = -spd(k);   % moving backward
    end
end
yaw = unwrap(deg2rad(yaw)); % no jumps at +/-180 deg

% Drop repeated points (vehicle stopped), then resample by distance
s    = [0; cumsum(vecnorm(diff(pos, 1, 1), 2, 2))];
keep = [true; diff(s) > 1e-6];
s    = s(keep);
pos  = pos(keep, :);
yaw  = yaw(keep);
spd  = spd(keep);

if numel(s) < 2
    error("extractScenarioPath:noMotion", ...
        "Actor %d does not move. Check that it is the ego and has waypoints.", ...
        ego.ActorID);
end

sq  = unique([(0:opts.Spacing:s(end))'; s(end)]);
pos = interp1(s, pos, sq);
yaw = interp1(s, yaw, sq);
spd = interp1(s, spd, sq);

if opts.Frame == "Zdown"
    pos(:, 2:3) = -pos(:, 2:3);
    yaw = -yaw;
end

scenarioPath.PathX     = pos(:, 1);
scenarioPath.PathY     = pos(:, 2);
scenarioPath.PathZ     = pos(:, 3);
scenarioPath.PathYaw   = yaw;
scenarioPath.PathSpeed = spd;

% Save, with a note of how the path was made
info.Frame   = opts.Frame;
info.Spacing = opts.Spacing;
info.Created = datetime("now");
if ~isfolder(opts.Folder), mkdir(opts.Folder); end
save(file, "scenarioPath", "info");
fprintf("Saved %s\n", file);
end