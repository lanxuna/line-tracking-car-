function plot_hand_push_maps(logFile, mappingFile, outputDir, automaticRun)
% Read one robot run and a manually checked Detection point-to-StationID map.
% Run plot_room_route once before use to create room_geometry.mat.
arguments
    logFile (1,1) string
    mappingFile (1,1) string = "checkpoint_mapping.csv"
    outputDir (1,1) string = "maps"
    automaticRun (1,1) logical = false
end

geometryFile = fullfile(fileparts(mfilename("fullpath")), "room_geometry.mat");
assert(isfile(geometryFile), "Run plot_room_route first, from the manual_sampling folder.");
g = load(geometryFile, "room", "route", "branchXY", "stations");

logHeaders = ["RunID", "Detection point", "Status", "Temperature_°C", "Humidity_%RH"];
readings = readCsv(logFile, logHeaders, ["RunID", "Status"]);
map = readCsv(mappingFile, ["StationID", "Detection point"], "StationID");
assert(height(readings) > 0 && all(~ismissing(readings.RunID)) && numel(unique(readings.RunID)) == 1, ...
    "Supply a robot CSV containing one nonempty RunID.");

eventNumber = readings.("Detection point");
assert(all(isfinite(eventNumber) & eventNumber >= 1 & eventNumber == fix(eventNumber)) ...
    && numel(unique(eventNumber)) == numel(eventNumber), ...
    "Robot Detection point values must be distinct positive integers.");
mapNumber = map.("Detection point");
assert(all(isnan(mapNumber) | (isfinite(mapNumber) & mapNumber >= 1 & mapNumber == fix(mapNumber))), ...
    "Mapping Detection point must be blank or a positive integer.");
map = map(~isnan(mapNumber), :);
map.StationID = strip(map.StationID);
assert(all(ismember(map.("Detection point"), eventNumber)), ...
    "A mapped Checkpoint is absent from this log. Check the run and mapping.");
assert(numel(unique(map.("Detection point"))) == height(map), ...
    "Each Checkpoint can be assigned to only one station.");
[knownStation, stationIndex] = ismember(map.StationID, string(g.stations.StationID));
assert(all(knownStation), "A mapped StationID is absent from the floor plan.");

[matched, mapIndex] = ismember(eventNumber, map.("Detection point"));
readings.StationID = strings(height(readings), 1);
readings.StationID(matched) = map.StationID(mapIndex(matched));
readings.X_m = nan(height(readings), 1);
readings.Y_m = nan(height(readings), 1);
readings.X_m(matched) = g.stations.X_m(stationIndex(mapIndex(matched)));
readings.Y_m(matched) = g.stations.Y_m(stationIndex(mapIndex(matched)));

temperature = readings.("Temperature_°C");
humidity = readings.("Humidity_%RH");
successful = ~ismissing(readings.Status) & strip(readings.Status) == "success";
plausible = isfinite(temperature) & isfinite(humidity) & humidity > 0 & humidity <= 100;
used = matched & successful & plausible;
gamma = log(humidity(used) ./ 100) + 17.62 .* temperature(used) ./ (243.12 + temperature(used));
readings.DewPoint_C = nan(height(readings), 1);
readings.DewPoint_C(used) = 243.12 .* gamma ./ (17.62 - gamma);
% Temperature/RH discomfort index for the indoor still-air survey.
readings.DI_C = nan(height(readings), 1);
readings.DI_C(used) = temperature(used) - 0.55 .* (1 - humidity(used)./100) .* (temperature(used)-14.5);
readings.MapUse = repmat("used", height(readings), 1);
readings.MapUse(~matched) = "not mapped";
readings.MapUse(matched & ~successful) = "sensor read unsuccessful";
readings.MapUse(matched & successful & ~plausible) = "invalid reading";

if ~isfolder(outputDir), mkdir(outputDir); end
writetable(readings, fullfile(outputDir, "reading_audit.csv"), "Encoding", "UTF-8");
assert(any(used), "No mapped, successful readings. See reading_audit.csv.");

% Repeated readings at one station contribute one median to the maps.
[group, stationID] = findgroups(readings.StationID(used));
stationCount = splitapply(@numel, temperature(used), group);
x = splitapply(@median, readings.X_m(used), group);
y = splitapply(@median, readings.Y_m(used), group);
t = splitapply(@median, temperature(used), group);
rh = splitapply(@median, humidity(used), group);
dew = splitapply(@median, readings.DewPoint_C(used), group);
di = splitapply(@median, readings.DI_C(used), group);
stations = table(stationID, x, y, stationCount, t, rh, dew, di, ...
    'VariableNames', {'StationID', 'X_m', 'Y_m', 'Readings', ...
    'Temperature_C', 'RH_percent', 'DewPoint_C', 'DI_C'});
writetable(stations, fullfile(outputDir, "station_readings.csv"), "Encoding", "UTF-8");
indexTable = g.stations(:, {'StationID', 'X_m', 'Y_m'});
indexTable.StationID = string(indexTable.StationID);
[hasReading, rowIndex] = ismember(indexTable.StationID, stationID);
indexTable.Temperature_C = nan(height(indexTable), 1);
indexTable.RH_percent = nan(height(indexTable), 1);
indexTable.DI_C = nan(height(indexTable), 1);
indexTable.Temperature_C(hasReading) = t(rowIndex(hasReading));
indexTable.RH_percent(hasReading) = rh(rowIndex(hasReading));
indexTable.DI_C(hasReading) = di(rowIndex(hasReading));
writetable(indexTable, fullfile(outputDir, "station_discomfort_index.csv"), "Encoding", "UTF-8");

xy = [x y];
canInterpolate = size(unique(xy, "rows"), 1) >= 3 && rank(xy - mean(xy, 1)) == 2;
room = g.room;
[xq, yq] = meshgrid(linspace(min(room(:,1)), max(room(:,1)), 241), ...
    linspace(min(room(:,2)), max(room(:,2)), 181));
inRoom = inpolygon(xq, yq, room(:,1), room(:,2));
values = [t rh dew di];
metricNames = ["Air temperature (°C)", "Relative humidity (%RH)", ...
    "Dew point (°C)", "Discomfort index (°C scale) | Indoor still air"];
if canInterpolate
    mapCaption = "Top: temperature/RH interpolation within sampled footprint | Bottom: station values only";
else
    mapCaption = "Point readings only: map needs at least three noncollinear stations";
end

fig = figure("Color", "w", "Position", [100 100 1540 1200]);
if isprop(fig, "Theme"), fig.Theme = "light"; end
layout = tiledlayout(fig, 2, 2, "TileSpacing", "compact", "Padding", "compact");
runLabel = "Hand-pushed sampling";
if automaticRun
    runLabel = sprintf("Automatic sampling | %d of %d stations measured", height(stations), height(g.stations));
    mapCaption = mapCaption + "   |   Crosses: no valid reading";
end
title(layout, runLabel + " | " + readings.RunID(1), "Interpreter", "none");
subtitle(layout, {mapCaption, "Provisional room alignment"});
for k = 1:4
    ax = nexttile(layout);
    hold(ax, "on");
    if k <= 2 && canInterpolate
        F = scatteredInterpolant(x, y, values(:,k), "linear", "none");
        z = F(xq, yq);
        z(~inRoom) = NaN;
        if any(isfinite(z), "all")
            im = imagesc(ax, xq(1,:), yq(:,1), z);
            im.AlphaData = isfinite(z);
        end
    end
    plot(ax, room(:,1), room(:,2), "k-", "LineWidth", 1.4);
    plot(ax, g.route(:,1), g.route(:,2), "-", "Color", [0.42 0.45 0.48]);
    plot(ax, g.branchXY(:,1), g.branchXY(:,2), "--", "Color", [0.55 0.40 0.30]);
    if k <= 2
        scatter(ax, x, y, 30, values(:,k), "filled", "MarkerEdgeColor", "k");
    else
        scatter(ax, x, y, 18, [0.15 0.25 0.28], "filled");
    end
    if automaticRun
        absent = g.stations(~ismember(string(g.stations.StationID), stationID), :);
        plot(ax, absent.X_m, absent.Y_m, "x", "LineStyle", "none", ...
            "Color", [0.20 0.23 0.26], "MarkerSize", 6, "LineWidth", 1.1);
        text(ax, absent.X_m + 0.13, absent.Y_m + 0.10, string(absent.StationID), ...
            "FontSize", 7, "BackgroundColor", "w");
    end
    if k >= 3
        offsets = 0.19 * ones(size(x));
        offsets(stationID == "P30" | x >= 10) = -0.19;
        labelY = y;
        labelY(stationID == "P30") = y(stationID == "P30") + 0.40;
        labelY(stationID == "P34") = y(stationID == "P34") - 0.40;
        dewLabel = compose("%.1f", values(:,k));
        onRight = offsets > 0;
        text(ax, x(onRight)+offsets(onRight), labelY(onRight), dewLabel(onRight), ...
            "FontSize", 7, "BackgroundColor", "w");
        text(ax, x(~onRight)+offsets(~onRight), labelY(~onRight), dewLabel(~onRight), ...
            "FontSize", 7, "BackgroundColor", "w", "HorizontalAlignment", "right");
    end
    axis(ax, "equal");
    xlim(ax, [min(room(:,1)) - 0.25, max(room(:,1)) + 0.25]);
    ylim(ax, [min(room(:,2)) - 0.25, max(room(:,2)) + 0.25]);
    if min(values(:,k)) < max(values(:,k))
        clim(ax, [min(values(:,k)), max(values(:,k))]);
    else
        clim(ax, values(1,k) + [-0.5, 0.5]);
    end
    set(ax, "YDir", "normal", "Box", "on", "Color", "w");
    if k <= 2
        colormap(ax, parula);
        colorbar(ax);
    end
    title(ax, metricNames(k));
    xlabel(ax, "x (m)");
    ylabel(ax, "y (m)");
end
exportgraphics(fig, fullfile(outputDir, "temperature_humidity_dewpoint_discomfort.png"), "Resolution", 200);
if automaticRun
    savefig(fig, fullfile(outputDir, "temperature_humidity_dewpoint_discomfort.fig"));
end
fprintf("Used %d of %d events at %d stations. Results: %s\n", ...
    nnz(used), height(readings), height(stations), outputDir);
end

function result = readCsv(file, required, textColumns)
opts = detectImportOptions(file, "VariableNamingRule", "preserve", "Encoding", "UTF-8");
assert(all(ismember(required, string(opts.VariableNames))), ...
    "Missing required CSV column(s) in %s.", file);
opts = setvartype(opts, textColumns, "string");
opts = setvartype(opts, setdiff(required, textColumns), "double");
result = readtable(file, opts);
end

