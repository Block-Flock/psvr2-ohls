// SPDX-License-Identifier: BSL-1.0
#pragma once
#ifdef _WIN32
#include <cstddef>
namespace lhmarker {
//! Only Linux desktop tools read the marker.
class Marker {
public:
	bool active() const{return false;}
	bool start(const char*) {return true;}
	void clear(){}
	bool write_line(const char*,size_t){return false;}
};
}
#else
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
namespace lhmarker {
// Advisory lock shared by patched producers. Kept as a file so a new
// process cannot open a different lock inode while an older owner exits.
class Marker {
	int dir_=-1, lock_=-1;
	unsigned long seq_=0;
	struct stat own_{};
	bool published_=false;
	static constexpr const char *name="psvr2-head-pose.txt";
	static bool safe_file(const struct stat&s) {
		return S_ISREG(s.st_mode) && s.st_uid==geteuid() && s.st_nlink==1;
	}
	bool target(struct stat&s) const {return fstatat(dir_,name,&s,AT_SYMLINK_NOFOLLOW)==0;}
	void close_fds() {
		if(lock_>=0)close(lock_);
		if(dir_>=0)close(dir_);
		dir_=lock_=-1;
	}
public:
	Marker()=default;
	Marker(const Marker&)=delete;
	Marker&operator=(const Marker&)=delete;
	~Marker(){clear();close_fds();}
	bool active() const{return dir_>=0 && lock_>=0;}
	// XDG_RUNTIME_DIR is required to be an absolute private directory.
	// Refuse symlinks of any component, '.'/'..', excessive path, and invalid mode.
	bool start(const char*path) {
		if(active()||!path||path[0]!='/'||strlen(path)>4095)return false;
		int fd=open("/",O_RDONLY|O_DIRECTORY|O_CLOEXEC);
		const char *p=path;
		while(fd>=0 && *p) {
			while(*p=='/')++p;
			if(!*p)break;
			const char *end=strchr(p,'/');
			size_t n=end?size_t(end-p):strlen(p);
			if(n>255||(n==1&&p[0]=='.')||(n==2&&p[0]=='.'&&p[1]=='.')){close(fd);return false;}
			char part[256];memcpy(part,p,n);part[n]=0;
			int child=openat(fd,part,O_RDONLY|O_DIRECTORY|O_CLOEXEC|O_NOFOLLOW);
			close(fd);fd=child;p+=n;
		}
		if(fd<0)return false;
		struct stat st{};
		if(fstat(fd,&st)||st.st_uid!=geteuid()||(st.st_mode&0777)!=0700){close(fd);return false;}
		dir_=fd;
		lock_=openat(dir_,"psvr2-head-pose.lock",O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW|O_NONBLOCK,0600);
		if(lock_<0||fstat(lock_,&st)||!safe_file(st)||flock(lock_,LOCK_EX|LOCK_NB)){
			close_fds();return false;
		}
		// Stale legacy regular marker, or previous crashed patched producer.
		if(target(st)){
			if(!safe_file(st)||unlinkat(dir_,name,0)){close_fds();return false;}
		}else if(errno!=ENOENT){close_fds();return false;}
		return true;
	}
	void clear(){
		if(!active()||!published_)return;
		struct stat cur{};
		// Do not unlink another producer's replacement (older non-cooperative
		// tools may not honor the lock). Same-UID malicious races are out of scope.
		if(target(cur)){
			if(safe_file(cur)&&cur.st_dev==own_.st_dev&&cur.st_ino==own_.st_ino &&
			   unlinkat(dir_,name,0)!=0 && errno!=ENOENT)return; // retry while alive
		}else if(errno!=ENOENT)return; // preserve ownership if stat temporarily fails
		published_=false;
	}
	bool write_line(const char*data,size_t n){
		if(!active()||!data||!n||n>256)return false;
		struct stat cur{};
		if(target(cur)){
			if(!published_||!safe_file(cur)||cur.st_dev!=own_.st_dev||cur.st_ino!=own_.st_ino){clear();return false;}
		}else if(errno!=ENOENT){clear();return false;}
		int fd=-1;char tmp[96];
		for(int i=0;i<8;++i){
			snprintf(tmp,sizeof(tmp),".psvr2-head-pose.%ld.%lu.tmp",long(getpid()),++seq_);
			fd=openat(dir_,tmp,O_WRONLY|O_CREAT|O_EXCL|O_NOFOLLOW|O_CLOEXEC|O_NONBLOCK,0600);
			if(fd>=0||errno!=EEXIST)break;
		}
		if(fd<0){clear();return false;}
		struct stat next{};
		const ssize_t bytes=write(fd,data,n);
		const bool ok=bytes==ssize_t(n)&&fstat(fd,&next)==0&&safe_file(next)&&
		               renameat(dir_,tmp,dir_,name)==0;
		close(fd);
		if(!ok){unlinkat(dir_,tmp,0);clear();return false;}
		own_=next;published_=true;return true;
	}
};
}
#endif
