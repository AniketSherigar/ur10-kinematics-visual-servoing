function [A] = roundMatrix(A)
s = size(A);
for c = 1:s(1)
    for r = 1:s(2)
        if (~isa((A(c,r)), 'sym'))
             A(c,r) = round((A(c,r)), 10);
        else
            if (length(symvar(A(c,r))) == 0)
                rounded = round(eval(simplify(A(c,r))),10);
                if (rounded == 0)
                    A(c,r) = rounded;
                end
                %A(c,r) = round(simplify(A(c,r)));
            else         
                A(c,r) = simplify(A(c,r));
            end
        end
    end
end
%A = vpa(A,5);

