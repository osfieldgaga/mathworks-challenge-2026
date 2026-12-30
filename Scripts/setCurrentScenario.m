function currentScenario = setCurrentScenario(currentScenario, source, cgFromRearAxle, opts)
%SETCURRENTSCENARIO Copy a scenario path into currentScenario.
%   Written by Claude (Anthropic), December 2026.
%
%   currentScenario = setCurrentScenario(currentScenario, source) copies PathX,
%   PathY, PathZ, PathYaw and PathSpeed, and sets:
%     initialPosition = [X Y Z]           (m)
%     initialRotation = [roll pitch yaw]  (rad)
%     nValid          = number of real points in the path arrays
%   Any other fields already in currentScenario are kept.
%
%   source can be:
%     - a name, such as "USCityBlock", saved in Scenarios in the project root
%       (the folder above the one holding this file)
%     - the path to a .mat file made by extractScenarioPath
%     - the struct returned by extractScenarioPath
%
%   setCurrentScenario(..., cgFromRearAxle) moves initialPosition forward by
%   that distance (m), so a CG-referenced vehicle starts with its rear axle
%   on the path. Default 0.
%
%   setCurrentScenario(..., BufferSize=N) pads the path arrays to N points by
%   repeating the last point, for models that need a fixed array size. Only
%   entries 1 to nValid are real path points. By default nothing is padded.

arguments
    currentScenario (1,1) struct
    source
    cgFromRearAxle (1,1) double = 0
    opts.BufferSize (1,1) double {mustBeInteger, mustBeNonnegative} = 0
end

if isstruct(source)
    path = source;
else
    path = loadScenarioPath(string(source));
end

nValid = numel(path.PathX);
if opts.BufferSize > 0 && nValid > opts.BufferSize
    error("setCurrentScenario:bufferTooSmall", ...
        "The path has %d points but BufferSize is %d. Use a larger buffer, " + ...
        "or extract the path again with a larger Spacing.", ...
        nValid, opts.BufferSize);
end

for f = ["PathX", "PathY", "PathZ", "PathYaw", "PathSpeed"]
    values = path.(f);
    values(end+1:opts.BufferSize, 1) = values(end);   % pad, if requested
    currentScenario.(f) = values;
end
currentScenario.nValid = nValid;

yaw0 = path.PathYaw(1);
currentScenario.initialPosition = [ ...
    path.PathX(1) + cgFromRearAxle*cos(yaw0), ...
    path.PathY(1) + cgFromRearAxle*sin(yaw0), ...
    path.PathZ(1)];
currentScenario.initialRotation = [0, 0, yaw0];
end

function scenarioPath = loadScenarioPath(source)
folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), "Scenarios");
target = regexprep(source, "\.mat$", "") + ".mat";

file = fullfile(folder, target);        % saved scenario name first
if ~isfile(file), file = target; end    % then a full or relative path
if ~isfile(file)
    listing = dir(fullfile(folder, "*.mat"));
    error("setCurrentScenario:notFound", ...
        "Could not find %s. Saved scenarios: %s", ...
        target, strjoin({listing.name}, ', '));
end

if ~ismember("scenarioPath", who("-file", file))
    error("setCurrentScenario:wrongFile", ...
        "%s was not made by extractScenarioPath. Driving Scenario Designer " + ...
        "files must be extracted first.", file);
end
data = load(file, "scenarioPath");
scenarioPath = data.scenarioPath;
end