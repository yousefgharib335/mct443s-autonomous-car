function [cameraError, found, debug] = laneDetection(imageGray, p)
%LANEDETECTION Find the most central plausible pair of dark lane markings.
% On Task 2, three road markings may be visible. Only consecutive detected
% markings are paired, preventing the full-road outer pair from being
% mistaken for a single lane. The best plausible pair is closest to image centre.

    if ndims(imageGray) == 3
        imageGray = uint8(mean(double(imageGray), 3));
    end
    [H, W] = size(imageGray);
    rowStart = max(1, floor(p.cameraRowStart*H));
    rowEnd = min(H, ceil(p.cameraRowEnd*H));
    imageCentre = (W+1)/2;
    selectedCentres = [];
    selectedSeparations = [];

    for row = rowStart:rowEnd
        dark = imageGray(row,:) <= p.darkThreshold;
        edges = diff([false, dark, false]);
        starts = find(edges == 1);
        ends = find(edges == -1)-1;
        widths = ends-starts+1;
        keep = widths >= 2 & widths <= 40 & starts > 1 & ends < W;
        starts = starts(keep);
        ends = ends(keep);
        if numel(starts) < 2
            continue;
        end

        centres = (starts+ends)/2;
        bestPair = [];
        bestScore = inf;
        for a = 1:numel(centres)-1
            b = a+1; % adjacent line candidates only; never skip a visible marking
            separationFraction = (centres(b)-centres(a))/W;
            if separationFraction >= p.minLaneWidthFraction && ...
               separationFraction <= p.maxLaneWidthFraction
                pairCentre = mean([centres(a), centres(b)]);
                centrePenalty = abs(pairCentre-imageCentre)/W;
                widthPenalty = abs(separationFraction-p.expectedLaneWidthFraction);
                score = centrePenalty + 0.20*widthPenalty;
                if score < bestScore
                    bestScore = score;
                    bestPair = [centres(a), centres(b)]; %#ok<AGROW>
                end
            end
        end
        if ~isempty(bestPair)
            selectedCentres(end+1) = mean(bestPair); %#ok<AGROW>
            selectedSeparations(end+1) = bestPair(2)-bestPair(1); %#ok<AGROW>
        end
    end

    numberOfRows = rowEnd-rowStart+1;
    requiredRows = max(3, ceil(numberOfRows/2));
    found = numel(selectedCentres) >= requiredRows;
    if found
        centrePixel = median(selectedCentres);
        cameraError = 2*(centrePixel-1)/(W-1)-1;
        if p.cameraNoiseStd > 0
            cameraError = cameraError + p.cameraNoiseStd*randn;
        end
        meanSeparation = median(selectedSeparations);
    else
        centrePixel = NaN;
        cameraError = 0;
        meanSeparation = NaN;
    end
    cameraError = max(-1, min(1, cameraError));
    debug = struct('validRows', numel(selectedCentres), ...
                   'requiredRows', requiredRows, ...
                   'centerPixel', centrePixel, ...
                   'meanLineSeparation', meanSeparation);
end
