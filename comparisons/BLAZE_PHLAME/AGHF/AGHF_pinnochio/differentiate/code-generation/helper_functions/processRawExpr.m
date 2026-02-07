function P = processRawExpr(R, lang, varType, outputName, outputForm, predefineOutput, outputSize)
% process the raw ccode output according to specified language (C or Matlab)

if strcmp(lang, 'C')
    ifC = true;
else
    ifC = false;
end

P = '';

if predefineOutput
    if ifC
        if strcmp(outputForm, 'eigen_matrix')
            if outputSize(2) == 1
                P = sprintf('Eigen::VectorXd %s = Eigen::VectorXd::Zero(%d);\n', outputName, outputSize(1));
            else
                P = sprintf('Eigen::MatrixXd %s = Eigen::MatrixXd::Zero(%d, %d);\n', outputName, outputSize(1), outputSize(2));
            end
        end
    else
        P = sprintf('%s = zeros(%d, %d);\n', outputName, outputSize(1), outputSize(2));
    end
end

for i = 1:length(R)
    % define variables like t45 = xxx;
    if ifC && ~isempty(varType)
        R_new = strrep(R{i}, '  t', [varType, ' t']);
    else
        R_new = strrep(R{i}, '  t', 't');
    end

    % change the default output variable name A0
    R_new = strrep(R_new, '  A0', outputName);

    if strcmp(outputForm, 'symbolic_raw')
        elevateIndex = true;
        bracketChange = '_';
    elseif strcmp(outputForm, 'eigen_matrix')
        elevateIndex = false;
        bracketChange = '()';
    else % matlab_matrix
        elevateIndex = true;
        bracketChange = '()';
    end

    if elevateIndex
        R_new_split = strsplit(R_new, {'[', '][', ']'});
        if length(R_new_split) > 3
            if outputSize(2) == 1
                R_new = [R_new_split{1}, '[', num2str(str2double(R_new_split{2}) + 1), ']', R_new_split{4}];
            else
                R_new = [R_new_split{1}, '[', num2str(str2double(R_new_split{2}) + 1), '][', num2str(str2double(R_new_split{3}) + 1), ']', R_new_split{4}];
            end

            if predefineOutput && strcmp(outputForm, 'symbolic_raw')
                R_new = [outputSize, ' ', R_new];
            end
        end
    else
        if outputSize(2) == 1
            R_new = strrep(R_new, '[0]', '');
        end
    end

    if outputSize(2) == 1
        if strcmp(bracketChange, '()')
            R_new = strrep(R_new, '[', '(');
            R_new = strrep(R_new, ']', ')');
        else
            R_new = strrep(R_new, '[', '');
            R_new = strrep(R_new, ']', '');
        end
    else
        if strcmp(bracketChange, '()')
            R_new = strrep(R_new, '][', ', ');
            R_new = strrep(R_new, '[', '(');
            R_new = strrep(R_new, ']', ')');
        else
            R_new = strrep(R_new, '][', '_');
            R_new = strrep(R_new, '[', '');
            R_new = strrep(R_new, ']', '');
        end
    end

    P = [P, R_new, newline];
end



end

