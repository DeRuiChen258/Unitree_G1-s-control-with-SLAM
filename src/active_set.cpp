#include "visual/control.hpp"
#include <qpOASES.hpp>
#include <chrono>
#include <cmath>
#include <stdexcept>
namespace visual {
struct ActiveSetQp::Impl {
    using Row=Eigen::Matrix<double,Eigen::Dynamic,Eigen::Dynamic,Eigen::RowMajor>;
    std::unique_ptr<qpOASES::SQProblem> solver;
    Row h[2],a[2];int n=0,m=0,current=-1;
};
ActiveSetQp::ActiveSetQp():impl_(new Impl){}
ActiveSetQp::~ActiveSetQp()=default;
void ActiveSetQp::reset(){impl_.reset(new Impl);}
QpResult ActiveSetQp::solve(const Mat& P,const Vec& q,const Mat& A,const Vec& l,const Vec& u,double tolerance,double time_limit){
    if(P.rows()!=P.cols()||P.rows()!=q.size()||A.cols()!=q.size()||A.rows()!=l.size()||l.size()!=u.size()
       ||q.size()==0||!P.allFinite()||!q.allFinite()||!A.allFinite()||l.array().isNaN().any()||u.array().isNaN().any()
       ||(l.array()>u.array()).any()||tolerance<=0||time_limit<=0)
        throw std::invalid_argument("Active-set QP dimensions/finite bounds");
    auto start=std::chrono::steady_clock::now();auto& p=*impl_;
    int n=q.size(),m=l.size();
    if(p.n!=n||p.m!=m){p.solver.reset();p.n=n;p.m=m;p.current=-1;}
    int next=(p.current+1)%2;p.h[next]=P;p.a[next]=A;
    Vec lower=l.cwiseMax(-qpOASES::INFTY),upper=u.cwiseMin(qpOASES::INFTY);
    qpOASES::int_t iterations=1000;qpOASES::real_t seconds=time_limit;
    qpOASES::returnValue code;
    if(!p.solver){
        p.solver=std::make_unique<qpOASES::SQProblem>(n,m,qpOASES::HST_POSDEF);
        qpOASES::Options options;options.setToReliable();options.printLevel=qpOASES::PL_NONE;
        options.initialStatusBounds=qpOASES::ST_INACTIVE;
        options.terminationTolerance=std::min(1e-8,tolerance);options.boundTolerance=1e-9;
        p.solver->setOptions(options);
        code=p.solver->init(p.h[next].data(),q.data(),p.a[next].data(),nullptr,nullptr,lower.data(),upper.data(),iterations,&seconds);
    }else{
        code=p.solver->hotstart(p.h[next].data(),q.data(),p.a[next].data(),nullptr,nullptr,lower.data(),upper.data(),iterations,&seconds);
    }
    p.current=next;QpResult out;out.code=code;out.status=qpOASES::MessageHandling::getErrorCodeMessage(code);
    out.iterations=iterations;out.x=Vec::Zero(n);Vec dual=Vec::Zero(n+m);
    p.solver->getPrimalSolution(out.x.data());p.solver->getDualSolution(dual.data());
    Vec constraint=A*out.x;
    out.violation=m?std::max(0.,std::max((l-constraint).maxCoeff(),(constraint-u).maxCoeff())):0.;
    out.primal=out.violation;out.dual=(P*out.x+q-dual.head(n)-A.transpose()*dual.tail(m)).lpNorm<Eigen::Infinity>();
    out.objective=.5*out.x.dot(P*out.x)+q.dot(out.x);
    out.wall_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    out.valid=code==qpOASES::SUCCESSFUL_RETURN&&out.x.allFinite()&&out.violation<=std::max(1e-6,tolerance*10);
    if(!out.valid)p.solver.reset();
    return out;
}
}
