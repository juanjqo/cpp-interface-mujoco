"""Writes OBJ files again with fewer digits: 0.01 mm for the positions, and what is seen for the rest."""
import sys

for f in sys.argv[1:]:
    out=[]
    for l in open(f):
        k=l.split(' ',1)[0]
        if k in('v','vn','vt'):
            n={'v':5,'vn':3,'vt':5}[k]
            out.append(k+' '+' '.join(('%.*f'%(n,float(x))).rstrip('0').rstrip('.') or '0' for x in l.split()[1:])+'\n')
        else: out.append(l)
    open(f,'w').writelines(out)
