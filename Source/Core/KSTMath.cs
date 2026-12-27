using System;
using System.Collections.Generic;

namespace KerbalStarTracker.Core
{
    // Double-precision vector and active quaternion, independent of Unity.
    public struct V3
    {
        public readonly double X, Y, Z;
        public V3(double x, double y, double z) { X=x; Y=y; Z=z; }
        public double this[int i] { get { return i==0?X:i==1?Y:Z; } }
        public double Norm2 { get { return X*X+Y*Y+Z*Z; } }
        public V3 Unit() { double n=Math.Sqrt(Norm2); if (!(n>0) || double.IsInfinity(n)) throw new ArgumentException("Bad vector"); return this*(1/n); }
        public static V3 operator +(V3 a,V3 b) { return new V3(a.X+b.X,a.Y+b.Y,a.Z+b.Z); }
        public static V3 operator -(V3 a,V3 b) { return new V3(a.X-b.X,a.Y-b.Y,a.Z-b.Z); }
        public static V3 operator *(V3 a,double s) { return new V3(a.X*s,a.Y*s,a.Z*s); }
        public static double Dot(V3 a,V3 b) { return a.X*b.X+a.Y*b.Y+a.Z*b.Z; }
        public static V3 Cross(V3 a,V3 b) { return new V3(a.Y*b.Z-a.Z*b.Y,a.Z*b.X-a.X*b.Z,a.X*b.Y-a.Y*b.X); }
        public static double AngleDeg(V3 a,V3 b) { return Math.Atan2(Math.Sqrt(Cross(a,b).Norm2),Dot(a,b))*180/Math.PI; }
    }
    public struct Q4
    {
        public readonly double W,X,Y,Z;
        public Q4(double w,double x,double y,double z) { W=w; X=x; Y=y; Z=z; }
        public Q4 Unit() { double n=Math.Sqrt(W*W+X*X+Y*Y+Z*Z); if (!(n>0) || double.IsInfinity(n)) throw new ArgumentException("Bad quaternion"); double s=(W<0?-1:1)/n; return new Q4(W*s,X*s,Y*s,Z*s); }
        public Q4 Inverse() { return new Q4(W,-X,-Y,-Z); } // unit only
        public V3 Rotate(V3 p) { var v=new V3(X,Y,Z); var t=V3.Cross(v,p)*2; return p+t*W+V3.Cross(v,t); }
        public static Q4 operator *(Q4 a,Q4 b)
        {
            var av=new V3(a.X,a.Y,a.Z); var bv=new V3(b.X,b.Y,b.Z);
            var v=bv*a.W+av*b.W+V3.Cross(av,bv);
            return new Q4(a.W*b.W-V3.Dot(av,bv),v.X,v.Y,v.Z);
        }
        public static double DistanceDeg(Q4 a,Q4 b)
        {
            Q4 d=(a.Inverse()*b).Unit();
            return 2*Math.Atan2(Math.Sqrt(d.X*d.X+d.Y*d.Y+d.Z*d.Z),Math.Abs(d.W))*180/Math.PI;
        }
        // Rotation matrix columns, stable near 180 degrees.
        public static Q4 FromColumns(V3 c1,V3 c2,V3 c3)
        {
            double a=c1.X,b=c2.X,c=c3.X,d=c1.Y,e=c2.Y,f=c3.Y,g=c1.Z,h=c2.Z,i=c3.Z;
            double t=a+e+i,s;
            Q4 q;
            if(t>0) { s=2*Math.Sqrt(1+t); q=new Q4(s/4,(h-f)/s,(c-g)/s,(d-b)/s); }
            else if(a>e && a>i) { s=2*Math.Sqrt(1+a-e-i); q=new Q4((h-f)/s,s/4,(b+d)/s,(c+g)/s); }
            else if(e>i) { s=2*Math.Sqrt(1+e-a-i); q=new Q4((c-g)/s,(b+d)/s,s/4,(f+h)/s); }
            else { s=2*Math.Sqrt(1+i-a-e); q=new Q4((d-b)/s,(c+g)/s,(f+h)/s,s/4); }
            return q.Unit();
        }
        public static Q4 Basis(V3 a,V3 b)
        {
            a=a.Unit(); b=(b-a*V3.Dot(a,b)).Unit();
            return FromColumns(a,b,V3.Cross(a,b));
        }
    }
    public static class AttitudeMath
    {
        public static V3 PixelRay(double xZero,double yZero,int width,int height,double verticalFovDeg)
        {
            double f=height/(2*Math.Tan(verticalFovDeg*Math.PI/360));
            return new V3((xZero-(width-1)*0.5)/f,-(yZero-(height-1)*0.5)/f,1).Unit();
        }
        // Davenport's q-method for unweighted Wahba loss:
        // maximize sum dot(reference, q.Rotate(observation)).
        // H=sum(r*b^T), z=sum(b cross r); active camera -> catalog.
        public static Q4 Wahba(IList<V3> b,IList<V3> r)
        {
            if(b.Count!=r.Count || b.Count<2) throw new ArgumentException("Wahba pairs");
            var h=new double[3,3]; V3 z=new V3();
            for(int k=0;k<b.Count;k++)
            {
                z=z+V3.Cross(b[k],r[k]);
                for(int i=0;i<3;i++) for(int j=0;j<3;j++) h[i,j]+=r[k][i]*b[k][j];
            }
            double tr=h[0,0]+h[1,1]+h[2,2];
            var m=new double[4,4]; m[0,0]=tr;
            for(int i=0;i<3;i++)
            {
                m[0,i+1]=m[i+1,0]=z[i];
                for(int j=0;j<3;j++) m[i+1,j+1]=h[i,j]+h[j,i]-(i==j?tr:0);
            }
            double[,] u; double[] eig=SymmetricEigen(m,out u);
            int kmax=0; for(int i=1;i<4;i++) if(eig[i]>eig[kmax]) kmax=i;
            return new Q4(u[0,kmax],u[1,kmax],u[2,kmax],u[3,kmax]).Unit();
        }
        public static double GeometryRatio(IList<V3> b)
        {
            var m=new double[3,3];
            foreach(V3 v in b) for(int i=0;i<3;i++) for(int j=0;j<3;j++) m[i,j]+=(i==j?1:0)-v[i]*v[j];
            double[,] u; double[] d=SymmetricEigen(m,out u);
            return Math.Min(d[0],Math.Min(d[1],d[2]))/Math.Max(d[0],Math.Max(d[1],d[2]));
        }
        // Jacobi diagonalization of small symmetric real matrices. Eigenvectors in columns.
        internal static double[] SymmetricEigen(double[,] input,out double[,] u)
        {
            var a=(double[,])input.Clone(); int n=a.GetLength(0); u=new double[n,n];
            for(int i=0;i<n;i++) u[i,i]=1;
            for(int it=0;it<100;it++)
            {
                int p=0,q=1; double max=0,scale=0;
                for(int i=0;i<n;i++)
                {
                    scale=Math.Max(scale,Math.Abs(a[i,i]));
                    for(int j=i+1;j<n;j++) if(Math.Abs(a[i,j])>max) {max=Math.Abs(a[i,j]);p=i;q=j;}
                }
                if(max<=1e-15*Math.Max(scale,1e-30)) break;
                double phi=0.5*Math.Atan2(2*a[p,q],a[q,q]-a[p,p]);
                double c=Math.Cos(phi),s=Math.Sin(phi),ap=a[p,p],aq=a[q,q],off=a[p,q];
                for(int k=0;k<n;k++) if(k!=p && k!=q)
                {
                    double x=a[k,p],y=a[k,q];
                    a[k,p]=a[p,k]=c*x-s*y; a[k,q]=a[q,k]=s*x+c*y;
                }
                a[p,p]=c*c*ap-2*c*s*off+s*s*aq;
                a[q,q]=s*s*ap+2*c*s*off+c*c*aq; a[p,q]=a[q,p]=0;
                for(int k=0;k<n;k++)
                {
                    double x=u[k,p],y=u[k,q]; u[k,p]=c*x-s*y; u[k,q]=s*x+c*y;
                }
            }
            var eig=new double[n]; for(int i=0;i<n;i++) eig[i]=a[i,i]; return eig;
        }
    }
}
