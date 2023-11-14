function C = sym2codestr(S)
% convert a symbolic expression to ccode style strings

ccode(S, 'File', 'tempRaNdOmNoRePeAt.txt');

fid = fopen('tempRaNdOmNoRePeAt.txt', 'r');

C = {};

tline = fgetl(fid);
while ischar(tline)
    C{end + 1} = tline;
    tline = fgetl(fid);
end

fclose(fid);

end

