// Small, single-threaded MuJoCo ABI bridge. All control logic lives in Rust.
#include <mujoco/mujoco.h>
#include <stdio.h>
#include <math.h>

static mjModel *m;
static mjData *d;
static int wheel[2], shoulder[2];
int load_plant(const char *path) {
    char err[1024] = {0};
    m = mj_loadXML(path, NULL, err, sizeof(err));
    if (!m) { fprintf(stderr, "%s\n",err); return 0; }
    if (m->ngeom!=11 || m->nu!=12 || m->nq!=19 || m->jnt_type[0]!=mjJNT_FREE) return 0;
    m->opt.timestep=.001;
    m->opt.integrator=mjINT_IMPLICITFAST;
    // Keep contact friction in the wheel plane. Original fixture inherits condim=1.
    for(int i=0;i<2;i++) {
        const char *name=i?"wheel_left":"wheel_right";
        int j=mj_name2id(m,mjOBJ_JOINT,name),g=mj_name2id(m,mjOBJ_GEOM,name);
        shoulder[i]=mj_name2id(m,mjOBJ_ACTUATOR,i?"shoulder1_left":"shoulder1_right");
        if(j<0||g<0||shoulder[i]<0||mj_name2id(m,mjOBJ_ACTUATOR,name)!=i) return 0;
        m->geom_condim[g]=3;
        wheel[i]=m->jnt_dofadr[j];
    }
    d=mj_makeData(m);
    return d!=NULL;
}
void reset_plant(double lean) {
    mj_resetData(m,d);
    d->qpos[2]=.1651;
    d->qpos[3]=cos(lean/2);
    d->qpos[5]=sin(lean/2);
    mj_forward(m,d);
}
void measure(double *v) {
    // Free joint orientation and local body rates. FLU -> positive forward lean and FRD yaw.
    mjtNum mat[9];
    mju_quat2Mat(mat,d->qpos+3);
    v[0]=asin(fmax(-1.,fmin(1.,-mat[6])));
    v[1]=d->qvel[4];
    v[2]=atan2(mat[7],mat[8]);
    v[3]=d->qvel[3];
    v[4]=-d->qvel[5];
    v[5]=d->qvel[wheel[0]]/(2*M_PI);
    v[6]=-d->qvel[wheel[1]]/(2*M_PI);
    v[7]=d->time;
    v[8]=d->qpos[0];
}
void advance(double r,double l,double reach,double push) {
    d->ctrl[0]=r; d->ctrl[1]=-l;
    d->ctrl[shoulder[0]]=reach; d->ctrl[shoulder[1]]=-reach;
    d->qfrc_applied[4]=push;
    mj_step(m,d);
}
void scene(double *out) {
    for (int i=1;i<11;i++,out+=11) {
        out[0]=m->geom_type[i];
        mju_copy3(out+1,m->geom_size+3*i);
        mju_copy3(out+4,d->geom_xpos+3*i);
        mju_mat2Quat(out+7,d->geom_xmat+9*i);
    }
}
double cg_offset(void) {
    mjtNum delta[3], body[3];
    const int id=mj_name2id(m,mjOBJ_BODY,"torso");
    mju_sub3(delta,d->subtree_com+3*id,d->xpos+3*id);
    mju_mulMatTVec3(body,d->xmat+9*id,delta);
    return -atan2(body[0],body[2]);
}
