
#ifndef _DRT_UTILS_STRING_HPP_
#define _DRT_UTILS_STRING_HPP_

#include <cassert>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include "mem.h"
#include "types.h"
#include "utils.h"

namespace utils {
  struct string final
  {
    struct substring final
    {
      string *str;
      u32 start, end; /* [start, end) */

      substring() noexcept : str(nullptr), start(0), end(0) {}

      substring(string *str, u32 start) noexcept
        : str(str), start(start), end(start)
      {}

      substring(string *str, u32 start, u32 end) noexcept
        : str(str), start(start), end(end)
      {}

      string *as(string *s) const noexcept {
        s->content = const_cast<char *>(str->unwrap()) + start;
        s->sz = end - start;
#ifndef NDEBUG
        s->msz = 0;
#endif
        return s;
      }

      string *as(string *s, u32 end) noexcept {
        s->content = const_cast<char *>(str->unwrap()) + start;
        s->sz = end - start;
#ifndef NDEBUG
        s->msz = 0;
#endif
        return s;
      }
    };

    struct conststring final
    {
      char const * const content;
      u32 const sz;

      conststring() noexcept : content(nullptr), sz(0) {}
      conststring(string const *str) noexcept
        : content(str->content), sz(str->sz)
      {}
      conststring(char const *str) noexcept
        : content(str), sz(str != nullptr ? ::strlen(str) : 0)
      {}
    };

    char *content;
    u32 sz; /* The C-style `\0' is excluded. */
    u32 msz;

    void init() noexcept {
      content = nullptr;
      sz = 0;
      msz = 0;
    }

    void free() noexcept {
      if (content != nullptr) {
        FREE(content);
        init();
      }
    }

    u32 size() const noexcept {
      return sz;
    }

    u32 capacity() const noexcept {
      return msz;
    }

    bool equal(utils::string const *s) const noexcept {
      assert(s != nullptr);
      return size() == s->size() && !::memcmp(unwrap(), s->unwrap(), size());
    }

    bool equal(char const *s) const noexcept {
      assert(s != nullptr);
      for (u32 i = 0; i < size(); ++ i)
        if (static_cast<u32>(content[i]) - static_cast<u32>(s[i]) || !s[i])
          return false;
      return s[size()] == '\0';
    }

    char const *unwrap() const noexcept {
      /*
       * This unwarps the string and returns the underlying character pointer,
       * which usually DOES not end with the general `\0'. To return a
       * C-style string, use `c_str()' instead.
       */
      return content;
    }

    char const *c_str() noexcept {
      /*
       * return a C-style string
       */
      if (likely(content != nullptr)) {
        reserve(sz + 1);
        content[sz] = '\0';
      }
      return content;
    }

    void wrap(char const *s) noexcept {
      /*
       * In this implementation, it is preferred to use string instead of
       * the general C-sytle string. Thus, sometimes, it might be necessary to
       * wrap a C-style string.
       */
      content = const_cast<char *>(s);
      sz = (s != nullptr ? ::strlen(s) : 0);
#ifndef NDEBUG
      msz = 0;
#endif
    }

    void wrap(char const *s, u32 start, u32 end) noexcept {
      content = const_cast<char *>(s) + start;
      sz = end - start;
#ifndef NDEBUG
      msz = 0;
#endif
    }

    bool empty() const noexcept {
      return sz == 0;
    }

    void replace(u32 idx, u32 olen, char const *str, u32 nlen) noexcept {
      assert(idx + olen <= sz);
      if (olen < nlen)
        reserve(sz + (nlen - olen));
      ::memmove(content + (idx + nlen), content + (idx + olen), sz - idx - olen);
      ::memcpy(content + idx, str, nlen);
    }

    void insert(u32 idx, char const *str, u32 len) noexcept {
      assert(idx <= sz);
      reserve(sz + len);
      ::memmove(content + (idx + len), content + idx, sz - idx);
      ::memcpy(content + idx, str, len);
      sz += len;
    }

    void catenate(char const *str, u32 len) noexcept {
      reserve(sz + len);
      ::memcpy(content + sz, str, len);
      sz += len;
    }

    void catenate(string const *str) noexcept {
      catenate(str->unwrap(), str->size());
    }

    void catenate(char const *str) noexcept {
      catenate(str, ::strlen(str));
    }

    void catenate(char c) noexcept {
      reserve(sz + 1);
      content[sz] = c;
      ++ sz;
    }

    void catenate(i32 i) noexcept {
      reserve(sz + 10);
      sz += ::sprintf(content + sz, "%i", i);
    }

    void catenate(u32 u) noexcept {
      reserve(sz + 10);
      sz += ::sprintf(content + sz, "%u", u);
    }

    void truncate(u32 len) noexcept {
      assert(len <= sz);
      sz = len;
    }

    void reset() noexcept {
      truncate(0);
    }

    void reserve(u32 least) noexcept {
      if (least <= msz)
        return;
      msz = leastsize(least);
      content = static_cast<char *>(REALLOC(content, msz));
    }
  };
}

#endif
