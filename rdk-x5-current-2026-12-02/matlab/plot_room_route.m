% Room outline, tape route, and transverse sampling marks.
% Origin: left end of the 11 m wall. x follows the wall, y points inward.
% Tape lengths transcribed from the annotated field sketch.
% Room-relative coordinates still depend on the anchor and assumed headings.

longWall = 11;
shortWall = 8.08;
sideWall = 8;
inset = (longWall - shortWall) / 2;
roomHeight = sqrt(sideWall^2 - inset^2);
room = [0 0; longWall 0; longWall-inset roomHeight; inset roomHeight; 0 0];

% One cell per straight tape section, in order from the assumed left start.
% Entries are consecutive distances in cm between the labelled features.
lengthsCm = {
     [34 116 120]              % 1: left start down to the first bend
     [121]
     [122 116 116 117 127]
     [116]
     [126 119 117 115 124]
     [118]
     [126 116 117 119 125]
     [120]
     [124 121 115 116 124]
     [121]
     [125 116 115 120 122]
     [120]
     [123 121 115 115 124]
     [118]
     [126 115 115 121 16 134]  % 15: up the left side of the tip
     [140 21 126 118 42]       % 16: tip down to the right-side kink
     [79 140]                  % 17: kink down to end
};

% Sampling marks occur after these entries in each section above.
markAfter = {
    [1 2]; []; [1 2 3 4]; []; [1 2 3 4]; []; [1 2 3 4]; []; ...
    [1 2 3 4]; []; [1 2 3 4]; []; [1 2 3 4]; []; ...
    [1 2 3 4]; [2 3 4]; [1]
};
alongM = cellfun(@(v) cumsum(v)/100, lengthsCm, "UniformOutput", false);
sectionLength = cellfun(@(v) v(end), alongM);

% Provisional placement in the room. Replace with measured anchor/headings.
firstBendXY = [0.70 0.50];
leftSlope_deg = 90;
% Green overlay: descending side moves ~148 pixels right and 495 down.
rightSlope_deg = atan2d(-495,148);
branchWidth_m = 0.33;
heading_deg = [-90 0 90 0 -90 0 90 0 -90 0 90 0 -90 0 ...
    leftSlope_deg rightSlope_deg -90]';
steps = sectionLength .* [cosd(heading_deg), sind(heading_deg)];
startXY = firstBendXY - steps(1,:);
route = startXY + [0 0; cumsum(steps, 1)];

markRows = cell(numel(alongM), 1);
for i = 1:numel(alongM)
    distances = alongM{i}(markAfter{i});
    markRows{i} = [repmat(i, numel(distances), 1), distances(:)];
end
marks = vertcat(markRows{:});

% Junctions of the 33 cm branch with the two sides of the tip.
% Locate a horizontal 33 cm connector on the corrected legs.
rightTip_m = branchWidth_m / cosd(rightSlope_deg);
branch = [15 sectionLength(15) + rightTip_m*sind(rightSlope_deg); 16 rightTip_m];

segment = marks(:, 1);
distance = marks(:, 2);
points = pointOnRoute(route, marks);
branchXY = pointOnRoute(route, branch);
id = compose("P%02d", (1:size(points, 1))');
stations = table(id, segment, distance, points(:,1), points(:,2), ...
    'VariableNames', {'StationID', 'Segment', 'Distance_m', 'X_m', 'Y_m'});
disp(stations)

figure("Color", "w", "Position", [100 100 1120 850]);
hold on
floorArea = patch(room(:,1), room(:,2), [0.96 0.97 0.98], ...
    "EdgeColor", [0.30 0.36 0.42], "LineWidth", 1.6);
tape = plot(route(:,1), route(:,2), "-", "Color", [0.11 0.16 0.22], ...
    "LineWidth", 1.7);
shortcut = plot(branchXY(:,1), branchXY(:,2), "--", ...
    "Color", [0.72 0.35 0.04], "LineWidth", 1.8);
sampleMarks = scatter(points(:,1), points(:,2), 28, "filled", ...
    "MarkerFaceColor", [0.00 0.42 0.47], "MarkerEdgeColor", "w");
labelsOnRight = id ~= "P30";
text(points(labelsOnRight,1) + 0.11, points(labelsOnRight,2), ...
    cellstr(id(labelsOnRight)), ...
    "FontSize", 9, "Color", [0.00 0.32 0.37]);
text(points(~labelsOnRight,1) - 0.11, points(~labelsOnRight,2), ...
    cellstr(id(~labelsOnRight)), "HorizontalAlignment", "right", ...
    "FontSize", 9, "Color", [0.00 0.32 0.37]);
text(route(1,1) + 0.12, route(1,2), "Start", "FontSize", 10);
text(route(end,1) - 0.13, route(end,2), "End", ...
    "HorizontalAlignment", "right", "FontSize", 10);

axis equal
xlim([-0.3, longWall + 0.3])
ylim([-0.3, roomHeight + 0.3])
xticks(0:longWall)
yticks(0:floor(roomHeight))
xlabel("x (m)")
ylabel("y (m)")
title({"Robot route and sampling marks", ...
       "Measured tape lengths; provisional placement in room"})
legend([floorArea, tape, sampleMarks, shortcut], ...
    ["Room boundary", "Tape centreline", "Sampling mark", "Cross-connection"], ...
    "Location", "southoutside", "Orientation", "horizontal")
set(gca, "FontSize", 11, "Box", "on", "TickDir", "out")

writetable(stations, "station_coordinates_provisional.csv");
save("room_geometry.mat", "room", "route", "branchXY", "stations");
exportgraphics(gcf, "room_route_matlab.png", "Resolution", 150);
if ~isfile("checkpoint_mapping.csv")
    mapping = table(stations.StationID, strings(height(stations), 1), ...
        'VariableNames', {'StationID', 'Detection point'});
    writetable(mapping, "checkpoint_mapping.csv", "Encoding", "UTF-8");
end

function xy = pointOnRoute(route, locations)
    first = route(locations(:,1), :);
    last = route(locations(:,1)+1, :);
    delta = last - first;
    segmentLength = hypot(delta(:,1), delta(:,2));
    distance = locations(:,2);
    assert(all(segmentLength > 0 & distance >= 0 & distance <= segmentLength), ...
        "Each mark or branch endpoint must lie within its segment.");
    xy = first + delta .* (distance ./ segmentLength);
end
