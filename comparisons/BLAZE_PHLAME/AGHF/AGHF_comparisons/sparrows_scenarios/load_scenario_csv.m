function [qstart, qgoal, obstacle_centers, obstacle_dims, n_obs] = load_scenario_csv(scene_name)

    obstacle_centers = [];
    obstacle_dims = [];
    
    % Open the CSV file for reading
    fid = fopen(scene_name, 'r');
    if fid == -1
        error('Cannot open file: %s', scene_name);
    end
    
    % Initialize the line counter
    line_number = 0;
    
    % Read the file line by line
    while ~feof(fid)
        % Get the next line from the file
        line = fgetl(fid);
        
        % Ensure the line is a character array (i.e., not End-Of-File)
        if ischar(line)
            % Increment the line counter
            line_number = line_number + 1;
            
            % Split the line by commas to parse individual elements
            tokens = strsplit(line, ',');
            
            % Check if all tokens are 'NaN'
            all_nan = all(strcmpi(tokens, 'NaN'));
            
            if line_number == 1
                % Process the first line to extract qstart
                % Convert tokens to numbers, skipping 'NaN' entries
                qstart = [];
                for i = 1:length(tokens)
                    if ~strcmpi(tokens{i}, 'NaN')  % Case-insensitive comparison
                        num = str2double(tokens{i});
                        if ~isnan(num)
                            qstart(end+1) = num; 
                        end
                    end
                end
            elseif line_number == 2
                % Process the second line to extract qgoal
                % Convert all tokens to numbers
                qgoal = str2double(tokens);
            elseif line_number >= 3
                if all_nan
                    continue
                end
                % Process subsequent lines to extract obstacle centers
                % Convert the first three tokens to numbers
                obstacle = str2double(tokens(1:3));
                obs_dim = str2double(tokens(4:6));
                obstacle_centers = [obstacle_centers; obstacle]; 
                obstacle_dims = [obstacle_dims; obs_dim];
            end
        end
    end
    
    % Close the file after reading
    fclose(fid);
    
    % Determine the number of obstacles
    n_obs = size(obstacle_centers, 1);

end