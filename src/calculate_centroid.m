function [clusters, centroids] = extractClustersAndCentroids(scans, labels)
    % Extract unique labels from DBSCAN results
    unique_labels = unique(labels);
    
    % Initialize cell array for clusters and matrix for centroids
    clusters = {};
    centroids = [];
    
    % Loop through each unique label
    for i = 1:length(unique_labels)
        label = unique_labels(i);
        
        % Ignore noise points labeled as -1
        if label == -1
            continue;
        end
        
        % Extract points corresponding to the current cluster label
        cluster_points = scans(labels == label, :);
        
        % Store cluster points in a cell array
        clusters{end+1} = cluster_points;
        
        % Compute the centroid of the cluster
        centroid = mean(cluster_points, 1);
        
        % Append centroid to centroids array
        centroids = [centroids; centroid];
    end
end
