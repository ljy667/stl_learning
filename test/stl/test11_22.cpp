#include <iostream>

using namespace std;

class A
{
    public:
    int var1, var2;
    int add(){
        return var1 + var2;
    }
};

int main()
{
    A ex;
    ex.var1 =3;
    ex.var2 =4; 

    int *p =&ex.var1;
    cout << *p << endl ;
    //定义成员函数指针 fun_p，它指向类 A 中、无参数、返回 int 的成员函数
    int(A::*fun_p)();
    fun_p =&A::add ; 

    cout << (ex.*fun_p)() <<endl;
    return 0; 
}