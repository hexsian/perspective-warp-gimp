/* Vacate mode: the source area becomes transparent, two adjacent quads
   leave no seam (row path and view path). */
#include <string.h>
#include "perspective_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
int main(void){
  int W=40,H=40; float *src=malloc(W*H*16);
  for(int i=0;i<W*H;i++){src[i*4]=1;src[i*4+1]=0.5f;src[i*4+2]=0.2f;src[i*4+3]=1;}
  /* two adjacent quads, shifted right by 10, whole image rotated none */
  PwQuad q[2]={0};
  double s0[4][2]={{0,0},{20,0},{20,40},{0,40}}, s1[4][2]={{20,0},{40,0},{40,40},{20,40}};
  for(int k=0;k<2;k++){ double (*s)[2]= k? s1:s0; for(int i=0;i<4;i++){q[k].s[i][0]=s[i][0];q[k].s[i][1]=s[i][1];q[k].d[i][0]=s[i][0]+(k?0:0);q[k].d[i][1]=s[i][1];}
    for(int i=0;i<4;i++){ q[k].d[i][0]+=8; }
    q[k].vacate=1; if(pw_quad_prepare(&q[k])||!q[k].ok){puts("prep fail");return 1;} }
  float row[40*4]; int bad=0;
  for(int oy=0;oy<H;oy++){ pw_quads_warp_row(q,2,W,H,src,W,H,4,0,0,W,H,oy,W,0,0,row);
    for(int ox=0;ox<W;ox++){ float a=row[ox*4+3];
      if(ox<7 && a>1e-4){bad++;} /* vacated, not covered */
      if(ox>=9 && ox<=47 && ox<W && a<0.999f && ox<39){bad++;} /* includes seam at 28 */ } }
  printf("row: bad=%d (a[3]=%.3f a[8]=%.3f a[28]=%.3f)\n",bad,row[3*4+3],row[8*4+3],row[28*4+3]);
  uint32_t *o=malloc(W*H*4); pw_quads_render_view(q,2,src,W,H,4,0,0,1,0,0,1,0,W,H,o,W);
  int seam=0; for(int y=2;y<H-2;y++) for(int x=9;x<38;x++) if((o[y*W+x]>>24)<250) seam++;
  printf("view seam px=%d, left alpha=%u\n",seam,o[5*W+2]>>24);
  /* two-buffer path == single-buffer path (tile read apart from samples) */
  {
    int bad2=0;
    for(int oy=0;oy<H;oy++){
      float a[40*4], b[40*4];
      pw_quads_warp_row(q,2,W,H,src,W,H,4,0,0,W,H,oy,W,0,0,a);
      /* base = the row's tile only; samples = the whole image */
      pw_quads_warp_row2(q,2,W,H,src,W,H,4,0,0,W,H,src,0,0,W,H,oy,W,0,0,b);
      for(int i=0;i<W*4;i++) if(fabsf(a[i]-b[i])>1e-6f) bad2++;
    }
    int x0,y0,x1,y1;
    pw_quads_required_samples(q,2,W,H,30,0,10,10,&x0,&y0,&x1,&y1);
    int nq=0; PwQuad none[1]; memset (none, 0, sizeof none);
    int ex0=-1,ey0=-1,ex1=-1,ey1=-1;
    pw_quads_required_samples(none,nq,W,H,30,0,10,10,&ex0,&ey0,&ex1,&ey1);
    printf("row2 diff=%d samples=[%d,%d)x[%d,%d) empty=%d\n",bad2,x0,x1,y0,y1,ex1==ex0);
    if(bad2||!(ex1==ex0)||!(x1>x0)) return 1;
  }
  free(src); free(o);
  return (bad||seam) ? 1 : 0;
}
