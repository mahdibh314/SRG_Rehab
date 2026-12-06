import sys, numpy, pandas, matplotlib, scipy
print("Python", sys.version.split()[0])
for m in (numpy, pandas, matplotlib, scipy):
    print(f"{m.__name__:12s} {m.__version__}")