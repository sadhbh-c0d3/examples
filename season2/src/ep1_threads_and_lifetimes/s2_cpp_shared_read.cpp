// create struct in main and launch a jthread to read from it
// modify the struct before launching, modify after jthread joins
// show race condition if modify while jthread in-flight

#include <cstdio>
#include <thread>
#include <chrono>
#include <string>
#include <print>

struct Foo
{
    std::string val;
};

__attribute__((noinline)) std::thread foo()
{
    Foo foo{"10"};
    return std::thread(
        [&]()
        {
            using namespace std::chrono_literals;
            std::this_thread::sleep_for(1s);
            std::print(stdout, "foo[1]: val={}\n", foo.val);
        });
}

__attribute__((noinline)) void bar_bad()
{
    Foo foo{"10"};
    {
        std::jthread(
            [v = std::move(foo.val)]()
            {
                std::print(stdout, "bar[1]: v={}\n", v);
            });
    }
    std::print(stdout, "bar[0]: foo.val={}\n", foo.val);
}

__attribute__((noinline)) void bar()
{
    Foo foo{"10"};
    {
        std::jthread(
            [&]()
            {
                std::print(stdout, "bar[1]: v={}\n", foo.val);
            });
    }
    std::print(stdout, "bar[0]: foo.val={}\n", foo.val);
}

__attribute__((noinline)) void baz_bad()
{
    Foo foo{"10"};

    auto h1 = std::jthread([f = std::move(foo)]()
                           { std::print(stdout, "baz[1]: val={}\n", f.val + "1"); });

    auto h2 = std::jthread([=]()
                           {
            using namespace std::chrono_literals;
            std::this_thread::sleep_for(1s);
        std::print(stdout, "baz[2]: val={}\n", foo.val + "2"); });
}

__attribute__((noinline)) void baz()
{
    Foo foo{"10"};

    auto h1 = std::jthread([&]()
                           { std::print(stdout, "baz[1]: val={}\n", foo.val + "1"); });

    auto h2 = std::jthread([&]()
                           {
            using namespace std::chrono_literals;
            std::this_thread::sleep_for(1s);
        std::print(stdout, "baz[2]: val={}\n", foo.val + "2"); });
}

__attribute__((noinline)) std::array<std::string, 4> baf_bad()
{
    Foo foo{"10"};
    std::array<std::string, 4> res;
    std::array<std::jthread, 4> threads;
    for (size_t i = 0; i != res.size(); ++i)
    {
        threads[i] = std::jthread([&res, v = std::move(foo.val), i]()
                                  { res[i] = v + std::to_string(i); });
    }
    return res;
}

__attribute__((noinline)) std::array<std::string, 4> baf()
{
    Foo foo{"10"};
    std::array<std::string, 4> res;
    std::array<std::jthread, 4> threads;
    for (size_t i = 0; i != res.size(); ++i)
    {
        auto &v = foo.val;
        threads[i] = std::jthread([&res, &v, i]()
                                  { res[i] = v + std::to_string(i); });
    }
    return res;
}

void test_foo()
{
    auto h = foo();
    h.join();
}

void test_bar()
{
    bar_bad();
    bar();
}

void test_baz()
{
    baz_bad();
    baz();
}

void test_baf_bad()
{
    auto res = baf_bad();
    for (size_t i = 0; i != res.size(); ++i)
    {
        std::print(stdout, "baf: res[{}]={}\n", i, res[i]);
    }
}

void test_baf()
{
    auto res = baf();

    for (size_t i = 0; i != res.size(); ++i)
    {
        std::print(stdout, "baf: res[{}]={}\n", i, res[i]);
    }
}

int main()
{
    test_foo();
    test_bar();
    test_baz();
    test_baf_bad();
    test_baf();

    return 0;
}