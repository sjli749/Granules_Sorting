function Granules_Sorting
global vid sys obj tracks frame trackID centroids bboxes ...
       mask assignments unassignedTracks unassignedDetections  frame_R frame_G nDetections  ...
       valuesOfColor reliableTracks m ratio BG Num F Frame; 

connectRelay; 
setupCamera; 
initializeTracks; 
detectionSetting; 
d = dialog('Name','Click to Break');
BG = [];
F = {};
recordBackground;
Num = 0;

while ishandle(d)
    getSingleFrame;
    detectObjects; 
    detectionToTrackAssignment; 
    updateAssignedTracks; 
    updateUnassignedTracks; 
    deleteLostTracks; 
    createNewTracks; 
    displayTrackingResults;
    sortObjects;
end
releaseRelay;
stopCamera;

%%
    function setupCamera
        vid = videoinput('avtmatlabadaptor64_r2009b', 1, 'F7M0_RGB8_1000x1000');
        vid.FramesPerTrigger = 1;
        vid.TriggerRepeat = Inf;
        vid.FrameGrabInterval = 1;
        set(vid,'ReturnedColorSpace','rgb');
        triggerconfig(vid,'manual');
        start(vid);
    end
%%    
    function connectRelay
        m = modbus('serialrtu','COM3');
        m.BaudRate = 38400;
    end
%%
    function initializeTracks
        tracks = struct(...
                    'id', {}, ...
                    'bbox', {}, ...
                    'kalmanFilter', {}, ...
                    'age', {}, ...
                    'totalVisibleCount', {}, ...
                    'consecutiveInvisibleCount', {},...
                    'valueOfColor',{},...
                    'centroid',{});
        trackID = 1;
    end
%%
    function detectionSetting
        sys.videoPlayer = vision.DeployableVideoPlayer(...
                    'Name','Original frame',...
                    'Location', [0 560],...
                    'CustomSize', [500 500],...
                    'Size','Custom');
        sys.maskPlayer = vision.DeployableVideoPlayer(...
                    'Name','Binary frame',...
                    'Location', [0 40],...
                    'CustomSize', [500 500],...
                    'Size','Custom');
      
        obj.detector = vision.ForegroundDetector(...
                    'NumGaussians',3,...
                    'NumTrainingFrames',40,...
                    'MinimumBackgroundRatio',0.3);
        obj.blobAnalyser = vision.BlobAnalysis(...
                    'BoundingBoxOutputPort',true,...
                    'AreaOutputPort',true,...
                    'CentroidOutputPort',true,...
                    'MinimumBlobArea',120,...
                    'LabelMatrixOutputPort',true);
      
        write(m,'coils',2,1);
        write(m,'coils',1,0);
    end
%%
    function recordBackground
        BG = getsnapshot(vid);     
    end
%%
    function getSingleFrame
        frame = getsnapshot(vid);
        Num = Num +1;
        F{Num} = frame;
    end
%%
    function detectObjects
        mask = obj.detector.step(frame);
        mask = imopen(mask, strel('rectangle', [3,3]));
        mask = imclose(mask, strel('rectangle', [3,3])); 
        mask = imfill(mask, 'holes');
        [~, centroids, bboxes, label] = obj.blobAnalyser.step(mask);
        frame_R = frame(:,:,1);
        frame_G = frame(:,:,2);
        nDetections = size(centroids, 1);
        
        for i = 1:nDetections
            PixelIdxList = find(label == i); 
            r = sum(frame_R(PixelIdxList));
            g = sum(frame_G(PixelIdxList));
            if  g == 0
                g = 1;
            end
            valuesOfColor(i) = r/g;
        end
    end
%% 
    function detectionToTrackAssignment      
        nTracks = length(tracks);    
        costMatrix = zeros(nTracks, nDetections);
        for i = 1:nTracks
            predict(tracks(i).kalmanFilter);
            costMatrix(i, :) = distance(tracks(i).kalmanFilter, centroids);
        end
        costOfNonAssignment = 20;
        [assignments, unassignedTracks, unassignedDetections] = ...
            assignDetectionsToTracks(costMatrix, costOfNonAssignment);
    end
%%
    function updateAssignedTracks
        numAssignedTracks = size(assignments, 1);
        for i = 1:numAssignedTracks
            trackIdx = assignments(i, 1);
            detectionIdx = assignments(i, 2);
            centroid = centroids(detectionIdx, :);
            bbox = bboxes(detectionIdx, :);
            valueOfColor = valuesOfColor(detectionIdx);

            correct(tracks(trackIdx).kalmanFilter, centroid);
            
            tracks(trackIdx).bbox = bbox;
            tracks(trackIdx).centroid = centroid;
            tracks(trackIdx).valueOfColor = tracks(trackIdx).valueOfColor + valueOfColor;
            tracks(trackIdx).age = tracks(trackIdx).age + 1;
            
            tracks(trackIdx).totalVisibleCount = ...
                tracks(trackIdx).totalVisibleCount + 1;
            tracks(trackIdx).consecutiveInvisibleCount = 0;
        end
    end
%%
    function updateUnassignedTracks
        for i = 1:length(unassignedTracks)
            ind = unassignedTracks(i);
            tracks(ind).age = tracks(ind).age + 1;
            tracks(ind).consecutiveInvisibleCount = ...
                tracks(ind).consecutiveInvisibleCount + 1;
        end
    end
%%
    function deleteLostTracks
        if isempty(tracks)
            return;
        end
        
        invisibleForTooLong = 10;
        ageThreshold = 4;
        
        ages = [tracks(:).age];
        totalVisibleCounts = [tracks(:).totalVisibleCount];
        visibility = totalVisibleCounts ./ ages;
        
        lostInds = (ages < ageThreshold & visibility < 0.3) | ...
            [tracks(:).consecutiveInvisibleCount] >= invisibleForTooLong;
        
        tracks = tracks(~lostInds);
    end
%%
    function createNewTracks
        centroids = centroids(unassignedDetections, :);
        bboxes = bboxes(unassignedDetections, :);
        valuesOfColor = valuesOfColor(unassignedDetections);

        for i = 1:size(centroids, 1)
            
            centroid = centroids(i,:);
            bbox = bboxes(i, :);
            valueOfColor = valuesOfColor(i);

            kalmanFilter = configureKalmanFilter('ConstantVelocity', ...
                centroid, [200, 50], [100, 25], 100);
            
            newTrack = struct(...
                'id', trackID, ...
                'bbox', bbox, ...
                'kalmanFilter', kalmanFilter, ...
                'age', 1, ...
                'totalVisibleCount', 1, ...
                'consecutiveInvisibleCount', 0, ...
                'valueOfColor', valueOfColor,...
                'centroid',centroid);
            
            tracks(end + 1) = newTrack;
            
            trackID = trackID + 1;
        end
    end

%% 
    function displayTrackingResults
  
        
        figure(1);
        set(gcf,'Units','pixels','Position',[500 40 600 800]);
        
        frame = im2uint8(frame);
        mask = uint8(repmat(mask, [1, 1, 3])) .* 255;
        
        minVisibleCount = 3;
        if ~isempty(tracks)
            reliableTrackInds = ...
                [tracks(:).totalVisibleCount] > minVisibleCount & [tracks(:).consecutiveInvisibleCount] < 1;
            reliableTracks = tracks(reliableTrackInds);

            if ~isempty(reliableTracks)
                bboxes = cat(1, reliableTracks.bbox);
                ids = int32([reliableTracks(:).id]);
                totalVisibleCounts = [reliableTracks(:).totalVisibleCount];
                colors = [reliableTracks(:).valueOfColor];
                ratio = [colors./totalVisibleCounts];
                labelsNumber = cellstr(int2str(ids'));

                frame = insertObjectAnnotation(frame, 'rectangle', ...
                    bboxes, labelsNumber, FontSize=56, Color='cyan');
                
                mask = insertObjectAnnotation(mask, 'rectangle', ...
                    bboxes, labelsNumber, FontSize=56, Color='cyan');

                
                tiledlayout(2,1)
                
                ax1 = nexttile;
                bar(ax1,ids,totalVisibleCounts);
                ylabel('Total frame capture');
                set(gca,'FontSize',20,'FontName','Arial');

                ax2 = nexttile;
                bar(ax2,ids,ratio);
                xlabel('Granule number');
                ylabel('R/G');
                set(gca,'FontSize',20,'FontName','Arial');                

            end
        end     
        sys.videoPlayer.step(frame);
        sys.maskPlayer.step(mask);  
       
        
    end
%%
    function sortObjects
        if ~isempty(reliableTracks)

            for j = 1 : length(reliableTracks)
                x(j) = reliableTracks(j).centroid(1);
                y(j) = reliableTracks(j).centroid(2);
            end

            n = find( 315< x & x< 780  & y > 760);
            if ~isempty(n)
                i = find( x(n) == min(x(n)) );

                
                if ratio(n(i)) > 1.9
                    write(m,'coils',1,1);
                    write(m,'coils',2,0);
                elseif  ratio(n(i)) < 1.9
                    write(m,'coils',2,1);
                    write(m,'coils',1,0);
                end
            
            end
        end
    end

%% 
    function releaseRelay
        write(m,'coils',1,0);
        write(m,'coils',2,0);
        delete(m);
    end
%%
    function stopCamera
        stop(vid);
        delete(vid);
    end
end