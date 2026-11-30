#include <cstdio>
#include <cassert>
#include <algorithm>
#include <thread>
#include <mutex>
#include <chrono>
#include <string>
#include <print>

struct Foo
{
    std::string val;
};

std::string foo_bad()
{
    Foo foo{"10"};
    {
        auto h = std::jthread([&]()
                              { foo.val += "2"; });
        foo.val = "103";
    }
    return foo.val;
}

std::string foo()
{
    Foo foo{"10"};
    {
        foo.val += "1";
        std::jthread([&]()
                     { foo.val += "2"; });
    }
    foo.val += "3";
    return foo.val;
}

std::string bar_bad()
{
    Foo foo{"10"};
    {
        foo.val += "1";
        auto h1 = std::jthread([foo = std::move(foo)]() mutable
                               { foo.val += "2"; });
        auto h2 = std::jthread([foo = std::move(foo)]() mutable
                               { foo.val += "3"; });
        foo.val += "4";
    }
    foo.val += "5";
    return foo.val;
}

std::string bar()
{
    Foo foo{"10"};
    {
        foo.val += "1";

        std::mutex m;
        auto h1 = std::jthread([&m, &foo]() mutable
                               {
                                std::unique_lock lk{m};
                                foo.val += "2"; });
        auto h2 = std::jthread([&m, &foo]() mutable
                               {
                                std::unique_lock lk{m};
                                foo.val += "3"; });
        {
            std::unique_lock lk{m};
            foo.val += "4";
        }
    }
    foo.val += "5";
    return foo.val;
}

void test_foo()
{
    auto res_bad = foo_bad();
    auto res = foo();

    std::print(stdout, "foo: res_bad={}\n", res_bad);
    std::print(stdout, "foo: res={}\n", res);

    assert(res == "10123");
}

void test_bar()
{
    auto res_bad = bar_bad();
    auto res = bar();

    std::print(stdout, "bar: res_bad={}\n", res_bad);
    std::print(stdout, "bar: res={}\n", res);

    std::ranges::sort(res);
    assert(res == "0112345");
}

int main()
{
    test_foo();
    test_bar();
    return 0;
}