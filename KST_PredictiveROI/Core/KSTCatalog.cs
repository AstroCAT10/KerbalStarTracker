using System;
using System.Collections.Generic;
using System.IO;
using System.Text;

namespace KerbalStarTracker.Core
{
    public sealed class KSTCatalog
    {
        private readonly V3[] vectors;
        private readonly int[] ids, pairA, pairB, kd;
        private readonly double[] angles;
        public readonly double VerticalFov, HorizontalFov, MinPair, MaxPair;
        public int Count { get { return vectors.Length; } }
        public int PairCount { get { return angles.Length; } }
        public V3 Vector(int row) { return vectors[row]; }
        public int ID(int row) { return ids[row]; }
        public int PairA(int i) { return pairA[i]; }
        public int PairB(int i) { return pairB[i]; }
        private static readonly object loadLock=new object();
        private static readonly Dictionary<string,KSTCatalog> cache=new Dictionary<string,KSTCatalog>(StringComparer.Ordinal);
        public static KSTCatalog LoadShared(string path)
        {
            path=Path.GetFullPath(path);
            lock(loadLock)
            {
                KSTCatalog c;
                if(!cache.TryGetValue(path,out c)) { c=Load(path); cache.Add(path,c); }
                return c;
            }
        }
        public static KSTCatalog Load(string filename)
        {
            using(var f=File.OpenRead(filename))
            using(var b=new BinaryReader(f))
            {
                if(Encoding.ASCII.GetString(b.ReadBytes(8))!="KSTIDX01") throw new InvalidDataException("Not a KST schema-1 index");
                int n=b.ReadInt32(),m=b.ReadInt32();
                if(n<8 || n>2000000 || m<1 || m>30000000 || f.Length!=48L+28L*n+16L*m)
                    throw new InvalidDataException("Index size/count mismatch");
                double vf=b.ReadDouble(),hf=b.ReadDouble(),min=b.ReadDouble(),max=b.ReadDouble();
                if(!(vf>0 && vf<180 && hf>0 && hf<180 && min>0 && min<max && max<180))
                    throw new InvalidDataException("Invalid index camera/angle metadata");
                var v=new V3[n]; var id=new int[n]; var a=new int[m]; var bb=new int[m]; var ang=new double[m];
                for(int i=0;i<n;i++) { var p=new V3(b.ReadDouble(),b.ReadDouble(),b.ReadDouble()); if(!(Math.Abs(p.Norm2-1)<1e-6)) throw new InvalidDataException("Nonunit catalog vector"); v[i]=p.Unit(); }
                var unique=new HashSet<int>();
                for(int i=0;i<n;i++) { id[i]=b.ReadInt32(); if(!unique.Add(id[i])) throw new InvalidDataException("Duplicate catalog ID"); }
                for(int i=0;i<m;i++) { ang[i]=b.ReadDouble(); if(!(ang[i]>=min-1e-8 && ang[i]<=max+1e-8) || (i>0 && ang[i]<ang[i-1])) throw new InvalidDataException("Invalid pair angle"); }
                for(int i=0;i<m;i++) a[i]=b.ReadInt32();
                for(int i=0;i<m;i++) { bb[i]=b.ReadInt32(); if(a[i]<0 || a[i]>=n || bb[i]<0 || bb[i]>=n || a[i]==bb[i]) throw new InvalidDataException("Invalid pair row"); }
                return new KSTCatalog(v,id,a,bb,ang,vf,hf,min,max);
            }
        }
        private KSTCatalog(V3[] v,int[] id,int[] a,int[] b,double[] ang,double vf,double hf,double min,double max)
        {
            vectors=v; ids=id; pairA=a; pairB=b; angles=ang;
            VerticalFov=vf; HorizontalFov=hf; MinPair=min; MaxPair=max;
            kd=new int[v.Length]; for(int i=0;i<kd.Length;i++) kd[i]=i;
            Build(0,kd.Length,0);
        }
        // Cached immutable median-split KD tree. All queries are read-only.
        private void Build(int lo,int hi,int axis)
        {
            if(hi-lo<=1) return;
            Array.Sort(kd,lo,hi-lo,Comparer<int>.Create((a,b)=>vectors[a][axis].CompareTo(vectors[b][axis])));
            int mid=(lo+hi)/2;
            Build(lo,mid,(axis+1)%3); Build(mid+1,hi,(axis+1)%3);
        }
        public int LowerBound(double x) { return Bound(x,false); }
        public int UpperBound(double x) { return Bound(x,true); }  // exclusive
        private int Bound(double x,bool upper)
        {
            int lo=0,hi=angles.Length;
            while(lo<hi) { int mid=lo+(hi-lo)/2; if(angles[mid]<x || (upper && angles[mid]==x)) lo=mid+1; else hi=mid; }
            return lo;
        }
        public int Nearest(V3 p,double maxChord,out double distance2)
        {
            int best=-1; distance2=maxChord*maxChord;
            Search(p,0,kd.Length,0,ref best,ref distance2);
            return best;
        }
        // Bounded complete radius query. False means overflow: discard this
        // observation instead of choosing a catalog ID from truncated results.
        public bool Within(V3 p,double maxChord,int maxResults,List<int> rows)
        {
            if(rows==null||!(maxChord>0&&maxChord<=2)||maxResults<1)
                throw new ArgumentException("Invalid radius query");
            rows.Clear();
            return SearchWithin(p,maxChord*maxChord,maxResults,rows,0,kd.Length,0);
        }
        private bool SearchWithin(V3 p,double d2,int cap,List<int> rows,int lo,int hi,int axis)
        {
            if(lo>=hi)return true;
            int mid=(lo+hi)/2,row=kd[mid],na=(axis+1)%3;
            V3 q=vectors[row];double delta=p[axis]-q[axis];
            if((p-q).Norm2<=d2)
            {
                if(rows.Count>=cap)return false;
                rows.Add(row);
            }
            if(delta<=0)
            {
                if(!SearchWithin(p,d2,cap,rows,lo,mid,na))return false;
                return delta*delta>d2||SearchWithin(p,d2,cap,rows,mid+1,hi,na);
            }
            if(!SearchWithin(p,d2,cap,rows,mid+1,hi,na))return false;
            return delta*delta>d2||SearchWithin(p,d2,cap,rows,lo,mid,na);
        }
        private void Search(V3 p,int lo,int hi,int axis,ref int best,ref double d2)
        {
            if(lo>=hi) return;
            int mid=(lo+hi)/2,row=kd[mid]; V3 q=vectors[row];
            double delta=p[axis]-q[axis],d=(p-q).Norm2;
            if(d<d2 || (d==d2 && (best<0 || row<best))) { d2=d;best=row; }
            int na=(axis+1)%3;
            if(delta<=0)
            {
                Search(p,lo,mid,na,ref best,ref d2);
                if(delta*delta<=d2) Search(p,mid+1,hi,na,ref best,ref d2);
            }
            else
            {
                Search(p,mid+1,hi,na,ref best,ref d2);
                if(delta*delta<=d2) Search(p,lo,mid,na,ref best,ref d2);
            }
        }
    }
}
