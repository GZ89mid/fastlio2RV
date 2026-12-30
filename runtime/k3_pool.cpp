// SPDX-License-Identifier: MIT
#include "k3_pool.hpp"
#include <spert.hpp>
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <sched.h>
#include <omp.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/syscall.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <thread>
#include <time.h>
#include <unistd.h>

namespace k3pool {
namespace {
using namespace std::chrono;
using Clock = steady_clock;
using Job = std::function<void(std::size_t)>;
thread_local unsigned depth = 0;
unsigned setting(const char* name,unsigned def,unsigned max) {
  const char* s=std::getenv(name);
  if (!s || !*s || std::string(s)=="auto") return def;
  char* tail=nullptr;
  auto x=std::strtoul(s,&tail,10);
  if (*tail || x>max || *s<'0' || *s>'9') throw std::invalid_argument(name);
  return static_cast<unsigned>(x);
}
long long cpu_ns() {
  timespec ts{};
  clock_gettime(CLOCK_THREAD_CPUTIME_ID,&ts);
  return ts.tv_sec*1000000000LL+ts.tv_nsec;
}
// SpeRT's one-core checkout can block when the hardware is full. Each
// cooperating process first takes one nonblocking, process-lifetime token.
// Abstract Unix sockets disappear on close or exit and need no lock files.
// A token counts capacity, not a CPU ID. SpeRT chooses the physical core.
struct Permit {
  int fd=-1;
  bool take(unsigned capacity) {
    fd=socket(AF_UNIX,SOCK_DGRAM|SOCK_CLOEXEC,0);
    if(fd<0) return false;
    sockaddr_un addr{};
    addr.sun_family=AF_UNIX;
    for(unsigned i=0;i<capacity;++i) {
      // Keep the v1 lock namespace shared with earlier K3 processes.
      int n=std::snprintf(addr.sun_path+1,sizeof(addr.sun_path)-1,"fastlio2npu.k3.pool.v1.%u",i);
      if(!bind(fd,reinterpret_cast<sockaddr*>(&addr),offsetof(sockaddr_un,sun_path)+1+n)) return true;
    }
    reset();
    return false;
  }
  void reset() { if(fd>=0) close(fd); fd=-1; }
  ~Permit(){reset();}
};
struct Slot {
  Permit permit;
  std::unique_ptr<spert::Stream> stream;
  bool busy=false;
  Clock::time_point used{};
};
struct Stats {
  unsigned long long calls=0,blocks=0,shrunk=0,width[9]{},work[8]{},ns[8]{};
  long tid[8]{};
};
struct Batch {
  const Job& fn;
  std::size_t count;
  std::atomic<std::size_t> next;
  std::atomic<bool> stop{false};
  std::mutex mu;
  std::condition_variable wake;
  unsigned done=0;
  Batch(const Job& f,std::size_t n,unsigned k):fn(f),count(n),next(k){}
};
struct alignas(128) Lane {
  Batch* batch=nullptr;
  unsigned id=0;
  int cpu=-1;
  long tid=-1;
  std::size_t work=0;
  long long ns=0;
  std::exception_ptr error;
};
void execute(spert::Context*,Lane* l) noexcept {
  auto& b=*l->batch;
  const int cpu=sched_getcpu();
  if (cpu>=8 && cpu<=15) {
    unsigned long vlenb=0;
    asm volatile("csrr %0, 0xc22" : "=r"(vlenb));
    if (vlenb==128) {
      ++depth;
      l->cpu=cpu;
      l->tid=syscall(SYS_gettid);
      const auto start=cpu_ns();
      try {
        for (std::size_t i=l->id;i<b.count && !b.stop.load(std::memory_order_relaxed);
             i=b.next.fetch_add(1,std::memory_order_relaxed)) {
          ++l->work;
          b.fn(i);
        }
      } catch (...) {
        l->error=std::current_exception();
        b.stop.store(true,std::memory_order_relaxed);
      }
      l->ns=cpu_ns()-start;
      --depth;
    }
  }
  std::lock_guard<std::mutex> lock(b.mu);
  ++b.done;
  b.wake.notify_one();
}
struct Pool {
  std::mutex mu;
  std::condition_variable available;
  std::array<Slot,8> slots;
  std::map<std::string,Stats> by_stage;
  unsigned cap=0,physical=0,idle=0,grants=0,releases=0,peak=0,live=0,cursor=0;
  bool hybrid=false;
  unsigned match_hosts=1;
  unsigned long long host_blocks=0;
  bool closing=false;
  Clock::time_point retry{};
  std::thread reaper;
  Pool() {
    cap=setting("K3_A100_CORES",8,8);
    idle=setting("K3_A100_IDLE_MS",0,3600000);
    hybrid=setting("K3_MATCH_HYBRID",0,1);
    match_hosts=std::max(1u,setting("K3_MATCH_HOSTS",1,4));
    std::ifstream model("/proc/device-tree/model");
    std::string name;
    std::getline(model,name,'\0');
    if (name.find("SpacemiT K3")==std::string::npos) cap=0;
    if (!cap) return;
    const auto backend=spert::default_backend();
    if (!backend.valid()) { cap=0; return; }
    const auto info=spert::backend_info(backend);
    physical=info.vlen==128 ? std::min<unsigned>(8,info.num_cores) : 0;
    cap=std::min(cap,physical);
    if (cap && idle) reaper=std::thread([this] {
      std::unique_lock<std::mutex> lk(mu);
      while (!closing) {
        available.wait_for(lk,milliseconds(std::max(1u,idle/2)),[this]{return closing;});
        if (closing) break;
        const auto now=Clock::now();
        for (auto& s:slots) if (s.stream && !s.busy && now-s.used>=milliseconds(idle)) {
          s.stream.reset();
          s.permit.reset();
          ++releases;
          --live;
        }
      }
    });
  }
  ~Pool() {
    { std::lock_guard<std::mutex> lk(mu); closing=true; available.notify_all(); }
    if (reaper.joinable()) reaper.join();
    if (hybrid) std::fprintf(stderr,"K3_HYBRID host_match_blocks=%llu\n",host_blocks);
    for (const auto& entry:by_stage) {
      const auto& s=entry.second;
      const char* key=entry.first.c_str();
      std::fprintf(stderr,"K3_POOL stage=%s calls=%llu blocks=%llu shrunk=%llu widths=",key,s.calls,s.blocks,s.shrunk);
      for (unsigned i=1;i<=8;++i) std::fprintf(stderr,"%llu%c",s.width[i],i==8?'\n':',');
      for (unsigned i=0;i<8;++i) if(s.work[i])
        std::fprintf(stderr,"K3_WORK stage=%s cpu=%u tid=%ld blocks=%llu cpu_ns=%llu\n",key,i+8,s.tid[i],s.work[i],s.ns[i]);
    }
    std::fprintf(stderr,"K3_GRANTS limit=%u peak=%u grants=%u expired=%u idle_ms=%u\n",cap,peak,grants,releases,idle);
  }

  unsigned run(const char* name,unsigned requested,std::size_t count,const Job& fn) {
    if(!cap || !count || !requested) return 0;
    const unsigned target=static_cast<unsigned>(std::min<std::size_t>({requested,cap,count}));
    const unsigned local=depth?1:0;
    unsigned width=local;
    Slot* used[8]{};
    Stats* stats=nullptr;
    {
      std::unique_lock<std::mutex> lk(mu);
      stats=&by_stage[name];
      while(true) {
        // Capture cached grants before asking SpeRT for more. A nested call
        // always has a lane and cannot wait for an ancestor's stream.
        for (unsigned j=0;j<cap && width<target;++j) {
          auto& s=slots[(cursor+j)%cap];
          if (s.stream && !s.busy) used[width++]=&s;
        }
        if(width<target && Clock::now()>=retry) {
          for(unsigned i=0;i<cap && width<target;++i) {
            auto& s=slots[i];
            if(s.stream) continue;
            if (!s.permit.take(physical)) { retry=Clock::now()+milliseconds(20); break; }
            std::unique_ptr<spert::Stream> stream;
            try { stream=std::make_unique<spert::Stream>(spert::default_backend(),1u); }
            catch (...) { s.permit.reset(); throw; }
            if (!stream->valid() || stream->core_count()!=1) {
              stream.reset(); s.permit.reset();
              retry=Clock::now()+milliseconds(100); break;
            }
            s.stream=std::move(stream);
            used[width++]=&s;
            ++grants;
            peak=std::max(peak,++live);
          }
        }
        if(width) break;
        if(!live || closing) return 0;
        available.wait(lk);
      }
      cursor=(cursor+1)%cap;
      for(unsigned i=local;i<width;++i) used[i]->busy=true;
    }
    Batch b(fn,count,width);
    Lane lanes[8];
    spert::Future futures[8];
    for(unsigned i=0;i<width;++i) {lanes[i].batch=&b; lanes[i].id=i;}
    std::exception_ptr error;
    bool failed=false;
    unsigned started=0;
    try {
      for(unsigned i=local;i<width;++i) {
        futures[i]=used[i]->stream->launch(spert::Grid{1},&execute,&lanes[i]);
        if(futures[i].valid()) ++started;
        else failed=true;
      }
    } catch(...) { error=std::current_exception(); }
    if(local && !error) { execute(nullptr,&lanes[0]); ++started; }
    std::size_t host=0;
    if(hybrid && !local && !error && started && std::string_view(name)=="match") {
      // On large scans the X100s can join the A100s on the irregular
      // searches. Keep small scans on just the caller and the A100 lanes.
      const int helpers=count>=32 ? std::min(int(match_hosts),omp_get_max_threads()) : 1;
#pragma omp parallel num_threads(helpers) if(helpers>1) reduction(+:host)
      {
        try {
          while(!b.stop.load(std::memory_order_relaxed)) {
            const auto i=b.next.fetch_add(1,std::memory_order_relaxed);
            if(i>=count) break;
            ++host;
            fn(i);
          }
        } catch(...) {
          b.stop.store(true,std::memory_order_relaxed);
          std::lock_guard<std::mutex> lk(b.mu);
          if(!error) error=std::current_exception();
        }
      }
    }
    // Sleep on the host instead of polling the scheduler. sync() below
    // remains the lifetime barrier even for exceptions and rejected tiles.
    {
      std::unique_lock<std::mutex> lk(b.mu);
      while (!b.wake.wait_for(lk,milliseconds(20),[&]{return b.done==started;})) {
        // Detect a rejected tile without turning long tree rebuilds into
        // a busy spin on the submitting X100.
        lk.unlock();
        bool pending=false;
        for(unsigned i=local;i<width;++i) {
          if (!futures[i].valid()) continue;
          if (futures[i].sync(0)==spert::Status::Timeout) pending=true;
        }
        lk.lock();
        if(!pending) break;
      }
    }
    for(unsigned i=local;i<width;++i)
      if(futures[i].valid() && futures[i].sync()!=spert::Status::Ok) failed=true;
    std::size_t completed=0;
    {
      std::lock_guard<std::mutex> lk(mu);
      auto& s=*stats;
      ++s.calls;
      ++s.width[width];
      if(width<target) ++s.shrunk;
      for(unsigned i=0;i<width;++i) {
        auto& l=lanes[i];
        if (l.error && !error) error=l.error;
        if(l.cpu>=8) {
          const unsigned c=l.cpu-8;
          s.work[c]+=l.work;
          s.ns[c]+=l.ns;
          s.tid[c]=l.tid;
          completed+=l.work;
        }
        if(used[i]) {
          used[i]->busy=false;
          used[i]->used=Clock::now();
        }
      }
      s.blocks+=completed;
      host_blocks+=host;
      completed+=host;
      available.notify_all();
    }
    if(error) std::rethrow_exception(error);
    if(!completed) return 0;
    if(failed || completed!=count) throw std::runtime_error(std::string("incomplete A100 task: ")+name);
    return width;
  }
};
Pool& pool() { static Pool p; return p; }
} // namespace
unsigned run(const char* name,unsigned cap,std::size_t n,const Job& fn) {
  return pool().run(name,cap,n,fn);
}
unsigned limit(){return pool().cap;}
bool inside() noexcept {return depth!=0;}
unsigned reserved(){auto& p=pool(); std::lock_guard<std::mutex> guard(p.mu); return p.live;}
} // namespace k3pool
