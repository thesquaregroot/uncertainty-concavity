pkg load signal

# for normalizing values into filter coefficients
normalize = @(v) ( v / norm(v) );

# for each of copy-pasting into C++ code
to_string = @(v) ( strcat(strjoin(arrayfun(@(x) num2str(x, 8),v,'UniformOutput',false),', '), "\n") );

# gaussian function and its derivates, calculated using wolfram alpha
#
# this is essentially doing the same thing as the `gaussian` function,
# just keeping it more general so we can use it derivatives as well
a = 8.0; # chosen semi-arbitrarily to give relatively even values in the output filter coefficients
f_g0 = @(x, L) ( exp( -0.5*(x/a)^2 ) );
f_g1 = @(x, L) ( -x / a^2 * exp( -0.5*(x/a)^2 ) );
f_g2 = @(x, L) ( (x^2 - a^2) / a^4 * exp( -0.5*(x/a)^2 ) );

filterSize = 41;
domainSize = a^2;
values = linspace(-domainSize/2, domainSize/2, filterSize);

midpoint = ceil(filterSize/2.0);

f0 = normalize(arrayfun(f_g0, values, filterSize));
f1 = normalize(arrayfun(f_g1, values, filterSize));
f2 = normalize(arrayfun(f_g2, values, filterSize));

hold off
plot(f0)
hold on
plot(f1)
plot(f2)

# formatting for ease of copy-and-paste into c++ code
out0 = to_string(f0)
out1 = to_string(f1)
out2 = to_string(f2)
