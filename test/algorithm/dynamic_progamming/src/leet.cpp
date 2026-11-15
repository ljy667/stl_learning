#include <vector>
#include <queue>
#include <string>

struct ListNode
{
    int val;
    ListNode* next;

    // 三种构造函数
    ListNode() : val(0), next(nullptr) {}
    ListNode(int x) : val(x), next(nullptr) {}
    ListNode(int x, ListNode* next) : val(x), next(next) {}

};


//链表两数相加
class solution {
public:
    ListNode* addTwoNumbers(ListNode* l1, ListNode* l2)
    {
        //开局创建dummy头， 储存求和的结果
        ListNode* dummy = new ListNode();
        ListNode* p = dummy ;  
        int c = 0 ;

        while(l1 && l2)
        {
            c += l1 -> val + l2 -> val;
            p -> next = new ListNode(c % 10);
            c /= 10 ; 
            p = p -> next , l1 = l1 -> next , l2 = l2 -> next ; 
        }

        while(l1)
        {
            c += l1 ->val ;
            p ->next = new ListNode(c % 10);
            c /= 10 ;
            p = p -> next , l1 = l1->next;
        }
        while (l2)
        {
            c += l2 ->val;
            p ->next = new ListNode(c % 10);
            c /= 10;
            p = p ->next , l2 ->next;
        }
        if (c) 
        {
            p -> next = new ListNode(c);
        }
        return dummy -> next ;
    }

};

//合并k个升序链表


ListNode* mergeKLists(std::vector<ListNode*>& lists)
{
    // 1. 最小堆：存储链表节点指针，自定义比较器Cmp
    priority_queue<ListNode* , std::vector<ListNode*> , Cmp> heap
    
    //把所有非空链表的头节点入堆，空链表直接跳过
    for(auto l:lists)  if (l) heap.push(l) ; 
    //辅助，串联新链表里所有节点
    ListNode* dummy = new ListNode(0) ;
    ListNode* tail = dummy ;

    //只要堆里还有东西，则还有待选节点

    //所有链表都经过堆这个中转站，挂到dummy头后面

    // 堆不为空，说明还有未拼接的节点
    while(heap.size()){
        auto t = heap.top();        // 取出当前最小值节点
        heap.pop();                 // 堆内删除该节点

        tail = tail -> next = t;

        // 如果当前节点还有下一个节点，放回堆参与后续比较
        if(t -> next)
            heap.push(t->next);  //把t->next元素放入k中比较，维持k中的元素为4个
    }
    return dummy -> next ;
}

//二分查找
int binarySearch(std::vector<int> &nums , int target)
{
    int i = 0 , j = nums.size() -1 ; 
    while( i <= j )
    {
        int m = i + (j-i)/2;
        if(nums[m] < target)
        {
            i = m + 1;
        }
        else if (nums[m] > target)
            j =  m -1 ;
        else 
            return  m ;
    }
    return -1 ;
}

int binarySearchInsertionSimple(std::vector<int>& nums , int target )
{
    int i = 0 , j = nums.size() - 1 ; 
    while(i <= j)
    {
        int m = i + (j-i) /2 ; //计算中点索引 m
        
        if(nums[m] < target){
            i = m + 1 ;
        }else if (nums[m] > target){
            j = m - 1;
        }
        else {
            return m ; 
        }
    }
    return i ;
}


//括号生成
{
    std::vector<std::string> ans ;
    std::vector<std::string> generateParenthesis(int n)
    {

    }
    
    /* 
    n：目标括号总对数
    lc：已使用的左括号数量
    rc：已使用的右括号数量
    seq：当前拼接的括号序列 
    */
    void dfs(int n , int lc , int rc , std::string seq)
    {
        //终止条件：左、右括号都用满n个 → 将合法序列存入结果ans
        if(lc == n && rc == n ){
            ans.push_back(seq);
            return;
        }
        //一对一对的添加
        if(lc < n)
            dfs( n, lc + 1 , rc , seq + '(');
        if(rc < n)
            dfs(n , lc , rc + 1 , seq + ')'); 
    }

}


/* 数字 n 代表生成括号的对数，请你设计一个函数，用于能够生成所有可能的并且 有效的 括号组合。
    示例 1：

    输入：n = 3
    输出：["((()))","(()())","(())()","()(())","()()()"]
    示例 2：

    输入：n = 1
    输出：["()"]

    「所有子集（任意长度，包含空集）」而不是全排列：总数是 (2^n)。
 */
 
class  soultion {
    bool valid(const std::string& str)
    {
        int balance = 0;
        for (char c:str)
        {
            if(c == '('){
                balance++;
            }else{
                balance--;
            }
            if(balance < 0)
            {
                return false;
            }
        }
        return balance == 0;
    }


    void generate_all(std::string& current , int n , std::vector<std::string>& result)
    {
        //当前str字符数量 == 2n
        if( n == current.size())
        {
            if(valid(current)){
                result.push_back(current);
            }
            return ;
        }
        current += '(' ;
        generate_all(current , n , result) ; 
        current.pop_back();
        current += ')' ;
        generate_all(current , n  , result);
        current.pop_back();
    }


    public:
        std::vector<std::string>  generateParenthesis(int n)
        {
            std::vector<std::string> result;
            std::string current;

            //括号组合数量必是2*n
            generate_all(current ,2*n , result);
            return result;
        }  



        /* 对给定的有序数组 nums 删除重复元素，在删除重复元素之后，每个元素只出现一次，并返回新的长度，
        上述操作必须通过原地修改数组的方法，使用 O(1) 的空间复杂度完成。

        由于给定的数组 nums 是有序的，因此对于任意 i<j，如果 nums[i]=nums[j]，
        则对任意 i≤k≤j，必有 nums[i]=nums[k]=nums[j]，即相等的元素在数组中的下标一定是连续的。
        利用数组有序的特点，可以通过双指针的方法删除重复元素。 */


        int removeDuplicates(std::vector<int>& nums)
        {
            int n = nums.size();
            if (n == 0)
            {
                return 0 ;
            }
            int fast = 1 , slow = 1;
            while(fast < n)
            {
                if(nums[fast] != nums[fast - 1]){
                    nums[slow] != nums[fast];
                    ++slow;
                }
                ++ fast ;
            }
            return slow;
        }

        /* 输入：haystack = "sadbutsad", needle = "sad"
            输出：0
            解释："sad" 在下标 0 和 6 处匹配。 */
        
        //暴力匹配
        int strStr(std::string haystack , std::string needle)
        {
            int n =  haystack.size()   , m = needle.size() ;
            for(int i =  0 ; i + m <= n ; i++ ){
                bool flag = true ; 
                for(int j = 0 ; j < m ; j++ ){
                    if(haystack[i+j] != needle[j]){
                        flag = false;
                        break;
                    }
                }
                if(flag){
                    return i;
                }
            }
            return -1;
        }


        /*  输入: dividend = 10, divisor = 3
            输出: 3
            解释: 10/3 = 3.33333.. ，向零截断后得到 3 */
        #include <climits>
        #include <algorithm>


    /*  我们需要将一个左边的「较小数」与一个右边的「较大数」交换，以能够让当前排列变大，从而得到下一个排列。
        同时我们要让这个「较小数」尽量靠右，而「较大数」尽可能小。
        当交换完成后，「较大数」右边的数需要按照升序重新排列。这样可以在保证新排列大于原来排列的情况下，使变大的幅度尽可能小。
        */

        void nextPermutation(std::vector<int>& nums)
        {
            int i = nums.size() -2 ;
            //向前找到一个 nums[i] < nums[i+1] 升序
            while ( i >= 0 && nums[i] >= nums[i+1]){
                i-- ; 
            }  
            if( i >= 0 ){
                int j = nums.size() - 1 ;  // 下标
                //向前找一个 nums[i] < nums[j]
                while( j >= 0  &&  nums[i] >= nums[j]){
                    j-- ;
                }
                std::swap(nums[i] , nums[j]);
            }
            std::reverse(nums.begin()+i+1 , nums.end());
        }

        //搜索旋转排序数组
        /*  输入：nums = [4,5,6,7,0,1,2], target = 0
            输出：4
            输入：nums = [4,5,6,7,0,1,2], target = 3
            输出：-1 
            输入：nums = [1], target = 0
            输出：-1

            但是这道题中，数组本身不是有序的，进行旋转后只保证了数组的局部是有序的，这还能进行二分查找吗？答案是可以的。
            可以发现的是，我们将数组从中间分开成左右两部分的时候，一定有一部分的数组是有序的。
            拿示例来看，我们从 6 这个位置分开以后数组变成了 [4, 5, 6] 和 [7, 0, 1, 2] 两个部分，其中左边 [4, 5, 6] 这个部分的数组是有序的，其他也是如此。
            */


            //逐个逼近
        int search(std::vector<int>& nums , int target)
        {
            int n = (int)nums.size();
            if(!n){
                return -1 ;
            }
            if(n == 1){
                return nums[0] == target ? 0 : -1 ;
            }
            int l = 0 , r = n - 1; //容器下标
            while( l <= r){
                int mid = (l+r)/2 ;
                if(nums[mid] == target) return mid;
                if(nums[0] <= nums[mid]){ // 左区间递增
                    if(nums[0] <= target && target < nums[mid]){ //在递增左区间里，右边界向前逼近
                        r = mid -1 ;    
                    }else{  //在右区间里 ，  右区间无序，左边界逐步向末尾逼近
                        l = mid+1 ;
                    }
                }else{  //右区间递增
                    if(nums[mid] < target && target <= nums[n-1]){  //在右区间里，左边界往右逼近
                        l = mid + 1;
                    }else{  //在左区间里，左区间无需，右边界逐步向队首递增
                        r = mid - 1;
                    }
                }
            } 
            return -1 ;
        }



        //再排序数组中查找元素的第一个和最后一个位置
        /* nums = [5,7,7,8,8,10], target = 8
        输出：[3,4]

        输入：nums = [5,7,7,8,8,10], target = 6
        输出：[-1,-1] 
        要找的是「第一个等于 target 的位置」（记为 leftIdx）和「第一个大于 target 的位置减一」（记为 rightIdx）。
        
        为了代码复用，如果 lower 为 true，则查找第一个大于等于 target 的下标，否则查找第一个大于 target 的下标
        */
        
        int binarySearch(std::vector<int>& nums , int target , bool lower)
        {
            int left = 0 , right = (int)nums.size() -1  , ans = (int)nums.size();
            while(left <= right)
            {
                int mid = (left + right) /2;
                if (nums[mid] > target || (lower && nums[mid] >= target)){
                    right = mid - 1 ;
                    ans = mid ;
                }else{
                    left = mid + 1;
                }
            }
            return ans ; 
        }

        std::vector<int> searchRange(std::vector<int>& nums , int target){
            int leftIdx = binarySearch(nums , target , true);        //左边界
            int rigthIdx = binarySearch(nums , target , false) -1 ;  //右边界

            if(leftIdx <= rigthIdx && rigthIdx < nums.size() && nums[leftIdx] == target && nums[rigthIdx] == target){
                return std::vector<int>{leftIdx , rigthIdx} ;
            }
            return std::vector<int> {-1 ,-1};
        }
        
        

        /*  输入: nums = [1,3,5,6], target = 5
            输出: 2

            输入: nums = [1,3,5,6], target = 2
            输出: 1

            输入: nums = [1,3,5,6], target = 7
            输出: 4     */

        int searchInsert(std::vector<int>& nums , int target)
        {
            int n = nums.size();
            int left = 0 ,right = n-1 ,ans = n;
            while(left <= right){  //二分法到最后一步，left = right , mid即为left的位置
                //得到的mid不一定是数组下标，所以要加上起点 `left`，才能得到中点位置。
                int mid = ((right - left) >>1 ) + left;
                // 等价于 int mid = left + (right - left)/2
                if(target <= nums[mid]){
                    ans = mid;
                    right = mid - 1;
                }else{
                    left = mid + 1;  
                }
            }
            return ans ;
        }


        

        //要压缩字符串 "3322251" ，
        //我们将 "33" 用 "23" 替换，将 "222" 用 "32" 替换，将 "5" 用 "15" 替换并将 "1" 用 "11" 替换。因此压缩后字符串变为 "23321511"。

        /*  - n=1 → `"1"`
            - n=2：读 n=1 的字符串：**1 个 1** → `"11"`
            - n=3：读 n=2 的字符串：**2 个 1** → `"21"`
            - n=4：读 n=3 的字符串：**1 个 2，1 个 1** → `"1211"`
            - n=5：读 n=4 的字符串：**1 个 1，1 个 2，2 个 1** → `"111221"` */

        std::string countAndSay(int n)
        {
            std::string prev =  "1" ;
            for(int i = 2 ; i <= n ; ++i){
                std::string curr = " " ;    // 
                int start = 0 ;         
                int  pos  = 0 ; 
                while(pos < prev.size()){
                    while(pos < prev.size() && prev[pos] == prev[start]){
                        pos++ ; 
                    }
                    curr += std::to_string(pos - start) + prev[start];
                    start = pos ;
                }
                prev = curr;
            }
            return prev; 
        }

        //组合总数
        /*  输入：candidates = [2,3,6,7], target = 7
            输出：[[2,2,3],[7]]
            解释：
            2 和 3 可以形成一组候选，2 + 2 + 3 = 7 。注意 2 可以使用多次。
            7 也是一个候选， 7 = 7 。
            仅有这两种组合。 

        candidates：候选数字数组
        target：当前还需要凑出来的剩余数值（不断变小）
        ans：最终所有合法组合结果集合，引用传递
        combine：收集的当前组合容器
        idx：candidate数字下标 */

        }


        {
            std::vector<std::vector<int>> combinationSum(std::vector<int>& candidates , int target)
            {
                std::vector<int> state ;  //子集，收集备用
                std::sort(candidates.begin() , candidates.end()) ;
                int start ;  //candidates中的索引
                std::vector<std::vector<int>> res; //结果列表

                return res; 
            }

            void backtrack(vector<int> &state, int target, vector<int> &choices, int start, vector<vector<int>> &res) {
                // 子集和等于 target 时，记录解
                if (target == 0) {
                    res.push_back(state);
                    return;
                }
                // 遍历所有选择
                // 剪枝二：从 start 开始遍历，避免生成重复子集
                for (int i = start; i < choices.size(); i++) {
                    // 剪枝一：若子集和超过 target ，则直接结束循环
                    // 这是因为数组已排序，后边元素更大，子集和一定超过 target
                    if (target - choices[i] < 0) {
                        break;
                    }
                    // 尝试：做出选择，更新 target, start
                    state.push_back(choices[i]);
                    // 进行下一轮选择
                    backtrack(state, target - choices[i], choices, i, res);
                    // 回退：撤销选择，恢复到之前的状态
                    state.pop_back();
                }
            }

        }



    std::vecotr<std::vector<int>> combinationSum2(std::vector<int>& candidates , int target)
    {
        std::vector<int> state ; //子集
        std::sort(candidates.begin() , candidates.end());
        int start = 0;
        std::vector<std::vector<int>> res; 
        backtrack(state , target , candidates , start , res);
        return res ;
    } 

    void backtrack(std::vector<int>& state , int target, std::vector<int>& choices , int start , std::vector<std::vector<int>> &res) 
    {   
        //在backtrack 对 state 进行检查
        //子集和等于 target 时 ， 记录解
        if(target == 0)
        {
            res.push_back(state) ;
            return ;
        }
        //遍历所有选择
        //减枝二：从start开始遍历 ， 避免生成重复子集
        //减枝三：从start开始遍历 ， 避免重复选择同一元素
        for(int i = start ; i < choices ; i++)
        {   
            if(target - choice[i] < 0){
                break;
            }

            if(i> start && choice[i] == choices[i - 1]){
                continue;
            }

            // 尝试：做出选择 ，更新target , start
            state.push_back([choice[i]]);
            // 进行下一轮选择 
            backtrack(state , target - choice[i] , choice , i + 1 ,res) ; 
            // 回退
            state.pop_back();
        }
    }

        /*  输入：nums = [1,2,3]
            输出：[[1,2,3],[1,3,2],[2,1,3],[2,3,1],[3,1,2],[3,2,1]]

            输入：nums = [0,1]
            输出：[[0,1],[1,0]]

            输入：nums = [1]
            输出：[[1]] */
        class solution{
            /* > 思想描述：
            1. 第 0 位，把数组中每一个元素轮流交换到位置 0，固定它；
            2. 递归去处理第 1 位，同样把后面所有元素轮流交换到位置 1，固定；
            3. ……
            4.  当 `x == nums.size()-1`：已经固定完前面所有位置，
                只剩最后一个元素，得到一组完整排列，存入结果。 */
            public:
                std::vector<std::vector<int>> permute(std::vector<int>& nums)
                {
                    dfs(nums , 0);
                    return  res ;
                }
            private:
                std::vector<std::vector<int>> res ; 
                void dfs(std::vector<int> nums , int x)
                {
                    if( x == nums.size() - 1)
                    {
                        res.push_back(nums) ; 
                        return ;
                    }
                    //从x位置开始向后
                    for(int i = x ; i < nums.size() ; i++)
                    {
                        std::swap(nums[i] , nums[x]);
                        dfs(nums , x+1);
                        std::swap(nums[i] , nums[x]) ; 
                    }
                }
            }




        /* 
            给定一个可包含重复数字的序列 nums ，按任意顺序 返回所有不重复的全排列
            nums = [1,1,2]
            输出：
            [[1,1,2],
            [1,2,1],
            [2,1,1]]
        */
        class Solution{
            public:
                std::vector<std::vevtor<int>> permuteUnique(std::vector<int>& nums)
                {
                    dfs(nums , 0);
                    return res ;
                }
            private:
                std::vector<std::vector<int>> res;
                void dfs(std::vector<int> &nums , int x)
                {
                    if(x == nums.size() - 1)
                    {
                        res.push_back(nums);
                        return ; 
                    }
                    std::set<int> st;
                    for(int i = x ; i < nums.size() ;i++)
                    {   
                        if(st.find(nums[i]) != st.end())
                            continue;
                        st.insert(nums[i]);
                        std::swap(nums[i] , nums[x]);
                        dfs(nums ,x+1);
                        std::swap(nums[i] , nums[x]);
                    }
                }
            }
    


            //86. 分隔链表
            /* 给你一个链表的头节点 head 和一个特定值 x ，
            请你对链表进行分隔，使得所有 小于 x 的节点都出现在 大于或等于 x 的节点之前。
            你应当 保留 两个分区中每个节点的初始相对位置。
            */

            /*   输入：head = [1,4,3,2,5,2], x = 3
                输出：[1,2,2,4,3,5]     
            */

    class Solution{
        public:
        ListNode* partition(ListNode* head , int x)
        {
            //在堆内新建值为0的链表节点
            ListNode* smlDummy = new ListNode(0) , *bigDummy = new ListNode(0) ;
            
            //遍历链表

            //别名 smlDummy 、bigDummy为链表首节点
            ListNode *sml = smlDummy , *big = bigDummy ;
            while (head != nullptr)
            {
                if(head -> val < x)
                {
                    sml -> next = head ;
                    sml -> next = head;
                    sml = sml -> next ;
                }else{
                    big -> next = head ;
                    big = big -> next ; 
                }
                head = head -> next ; //遍历链表
            }

            sml -> next = bigDummy ->next;
            big -> next = nullptr;

            return smlDummy -> next ;

        }
        

    }

        //242.有效的字母异位词
        /*  输入: s = "anagram", t = "nagaram"
            输出: true
            示例 2:

            输入: s = "rat", t = "car"
            输出: false */

        #include <unordered_map>

        class solution
        {
        public:
            bool isAnagram(std::string , std::string t)
            {
                if(s.length() != t.length())
                {
                    return false ; 
                }
                std::unordered_map<char , int> dic ;
                //统计字符串s 个字符数量， 遇到 +1;
                for(char c:s)
                {
                    dic[c] += 1;
                }
                //统计字符串t各字符的数量 ， 遇到-1
                for(char c:t){
                    dic[c] -= 1 ;              
                }

                for(auto kv : dic){
                    if(kv.second != 0)
                        return false ; 
                }

                return true ;
            }        
        };

        // 946 验证栈序列
        // 给定压入序列 pushed 和弹出序列 popped ，
        // 则压入 / 弹出操作的顺序（即排列）是 唯一确定 的
        //#include <stack>
        //pushed = [1,2,3,4,5], popped = [4,5,3,2,1]
        // 为何4可以先传出，因为4压入前，5还没压入
        
        /* "    push(val)：入栈，元素压栈顶
                pop()：弹出栈顶，不返回元素
                top()：返回栈顶引用，不删除
                empty()：判空
                size()：元素个数" */
        #include <stack>
        class Solution {
            public:
                bool validateStackSequences(std::vector<int>& pushed , std::vector<int>& popped)
                {
                    std::stack<int> stk;
                    int i = 0 ;
                    for(int num : pushed)
                    {
                        stk.push(num) ;  // num入栈
                        while (!stk.empty() && stk.top() == popped[i])
                        {
                            stk.pop() ;
                            i++ ;
                        }
                    }
                    return stk.empty() ; // 弹出则stk为空
                }
        };

    //  54 螺旋矩阵
    /*  输入：matrix = [[1,2,3],[4,5,6],[7,8,9]]
        输出：[1,2,3,6,9,8,7,4,5] */


    class Soltuion{
        public:
        std::vector<int> spiralOrder(std::vector<std::vector<int>>& matrix)
        {
            if(matrix.empty()) return {};
            // l （动态遍历左边界） ， r 矩阵列数 (动态右边界)， t（动态上边界） ;   b = 矩阵行数（动态下边界），  :
            int l = 0 , r = matrix[0].size() - 1 , t = 0 , b = matrix.size() - 1 ; 
            std::vector<int> res ; 
            while(true){

                //四个边界分别作为遍历起点
                //break条件， 基于方向 判断左右边界是否冲突越界
                for(int i = l ; i <= r ; i++) res.push_back(matrix[t][i]) ; 
                    if(++t > b)  break;  //判断列 上边界减少
                
                for(int i = t ; i <= b ; i++) res.push_back(matrix[i][r]) ;
                    if(l > --r) break;

                for(int i = r ; i >= l ; i--) res.push_back(matrix[b][i]) ;
                    if(t > --b) break ; 

                for(int i = b ; i >= t ; i--) res.push_back(matrix[i][l]) ;
                    if(++l > r) break;
            }
            return res ;
        }
    };



    //55 跳跃游戏
    /* 
    输入：nums = [2,3,1,1,4]
    输出：true
    解释：可以先跳 1 步，从下标 0 到达下标 1, 然后再从下标 1 跳 3 步到达最后一个下标。
 
    输入：nums = [3,2,1,0,4]
    输出：false
    解释：无论怎样，总会到达下标为 3 的位置。但该下标的最大跳跃长度是 0 ， 所以永远不可能到达最后一个下标。 */

    class Solution{
        public:
        //所有元素决定的跳跃区间把整个数组都覆盖了
        
        //遍历每个位置i ， 只需考虑每个前面的位置 可以跳过来
        bool canJump(std::vector<int>& nums)
        {
            for(int i = 0 , j = 0 ;  i < nums.size() ; i++)
            {
                if(j < i)
                    return false;
                j = std::max(j , i + nums[i]) ; 
            }
            return true ; 
        }
    };



    //选择排序算法
    void selection(int a[] , int  n)
    {
        //每一轮确定一个最小值的位置
        //只需要排 n‑1 轮，最后一个元素自然有序，没问题。

        //维护中间变量 minIndex
        for(int i = 0 ; i < n - 1 ; i++)
        {
            int minIndex  =  i ; //     
            for(int j = i+1 ; j < n ; j++)
            {
                if(a[j] < a[minIndex])
                {
                    minIndex = j ; 
                }
            }
            if(minIndex != i)
            {
                std::swap(a[i] , a[minIndex]);
            }
        }
    }


    void selection(std::vector<int> a )
    {
        int n = a.size();
        for(int i = 0 ; i< n-1  ; i++)
        {
            int minIndex = i ;
            for(int j = i+1 ; j < n ; j++)
            {
                if(a[j] < a[minIndex])
                {
                    minIndex = j ; 
                }
            }
            if(minIndex != i)
            {
                std::swap(a[i] , a[minIndex]);
            }
        }
    }


    //快速排序
    void quicksort(std::vector<int>& a ,int l , int r)
    {
        if( l > r) return ; 
        int piovt_index  = partition(a,l,r);

        //piovt_index 不作为 两侧排序的边界
        quicksort(a, l , piovt_index - 1);
        quicksort(a, piovt_index + 1  , r);
    }

    int  partition(std::vector<int>& a , int l , int r)
    {   
        //选择最后一个元素作为pivot
        // < 基准的 放左边， > 基准的放右边， 左右两侧再递归处理
        int pivot = a[r] ; 
        int i = l - 1 ;

        for(int j = l ; j < r ; j++)
        {
            if(a[j] < pivot) {
                i++; 
                // 进入if ，即找到一个pivot右侧的一个元素
                // i为放置元素索引
                std::swap(a[i] , a[j]) ;
            }
        }
        //将pivot 放到正确的位置
        std::swap(a[i+1] , a[r]) ;  //小于pivot的数量为 i , piovt
        //返回pivot的位置
        return i + 1 ; 
    }


        /* 爬楼梯最小代价：动态规划 */
    int minCostClimbingStairsDP(std::vector<int> &cost) {
        int n = cost.size() - 1 ; 
        if(n == 1 || n == 2)
        {
            return cost[n];
        }
        std::vector<int> dp(n+1) ; 
        dp[1] = cost[1] ;
        dp[2] = cost[2] ;

        for(int i = 3 ; i <= n ;i++)
        {
            dp[i] = min(dp[i-1], dp[i-2]) + cost[i] ;
        }
        return dp[n] ; 
    }


    int minCostClimbingStairsDPComp(std::vector<int> &cost) {
       int n = cost.size() - 1;
       if(n == 1 || n == 2)
       {
            return cost[n] ; 
       }
       int a = cost[1] , b = cost[2];
       for(int i = 3 ; i <= n ; i++)
       {
            int tmp = b;
            b = min(a, tmp) + cost[i] ; 
            a = tmp ; 
       }
       return b ; 
    }

    int minPathSumDFS(std::vector<std::vector<int>>& grid , int i , int j)
    {
        if(i == 0 && j == 0)
        {
            return grid[0][0];
        }

        if(i < 0 || j < 0 )
            return INT_MAX;

        int  up = minPathSumDFS(grid , i-1 , j);
        int left = minPathSumDFS(grid , i , j - 1 );

        return std::min(left , up) != INT_MAX ? std::min(left , up) + grid[i][j] : INT_MAX ;
    }


    int minPathSumDFSMem(std::vector<std::vector<int>> &grid, std::vector<std::vector<int>> &mem, int i, int j) {
        if (i == 0 && j == 0)
        {
            return grid[0][0];
        }

        if(i < 0 || j < 0 )
            return INT_MAX;

        if(men[i][j] != -1)
        {
            return men[i][j] ; 
        }
        int  up = minPathSumDFS(grid , i-1 , j);
        int left = minPathSumDFS(grid , i , j - 1 );
        men[i][j] = std::min(left,up) != INT_MAX ? std::min(left, up) + grid[i][j] : INT_MAX ;
        return men[i][j] ;
    }


    int minPathSumDP(std::vector<std::vector<int>> & grid)
    {   
        // n  
        int n = grid.size() , m = grid[0].size() ; 
        std::vector<std::vector<int>> dp(n  , std::vector<int> (m));
        dp[0][0] = grid[0][0];
        // 状态转移：首行
        for(int j = 1 ; j < m ; j++)
        {
            dp[0][j] = dp[0][j-1] + grid[0][j];
        }
        // 状态转移：首列
        for(int i = 1 ; i < n ; i++)
        {
            dp[i][0] = dp[i-1][0] + grid[i][0] ; 
        }
        // 状态转移：其余行和列
        for(int i = 1 ; i < n ; i++){
            for(int j = 1 ; j < m ; j++)
            {
                dp[i][j] = std::min(dp[i][j-1] , dp[i-1][j]) + grid[i][j];
            }
        }
        return dp[n-1][m-1];
    }
    


    // 相交链表（双指针，清晰图解）
    class Solution {
    public:
        ListNode* getIntersection(ListNode* headA , ListNode* headB)
        {
            // 若遍历完a , 再遍历b  , 
            ListNode* A = headA  , *B = headB ;
            while (A != B)
            {
                A = A != nullptr ? A->next : headB;
                B = B != nullptr ? B->next : headA; 
            }   
            return A ; 
        }

        bool validdateStackSequences(std::vector<int>& pushed , std::vector<int>& popped)
        {
            std::stack<int> stk;
            int i = 0;
            for(int num : pushed)
            {
                stk.push(num);
                while(!stk.empty() && stk.top() == popped[i])  //循环判断与出栈
                {
                    stk.pop() ;
                    i++ ; 
                }
            }
            return stk.empty();
        }
    };

    // = ===========================================================
    //0-1背包问题
    //状态[i,c] 对应的子问题为：前i个物品在容量为c的背包中的最大价值， 记为dp[i,c]
    int KnapsackDP(std::vector<int> &wgt , std::vector<int> &val , int cap)
    {
        int n = wgt.size() ; 
        std::vector<std::vector<int>> dp(n+1 , std::vector<int>(cap+1 ,0));
        for(int i = 1; i<= n; i++)
        {
            for(int c = 1 ;c <= cap; c++)
            {
                if(wgt[i-1] > c)
                {
                    dp[i][c] = dp[i-1][c] ;
                }else{
                //这里的val[i-1] 为 物品i的价值
                    dp[i][c] = std::max(dp[i-1][c] ,dp[i-1][c-wgt[i-1]] + val[i-1]);
                }
            }
        }
        return dp[n][cap] ;
    }

    // 暴力搜索
    int knapsackDFS(std::vector<int> &wgt , std::vector<int> &val , int i , int c)
    {
        /*   递归参数：状态 
             返回值：子问题的解 
             终止条件：当物品编号越界 或背包剩余容量为 时，终止递归并返回价值 
             剪枝：若当前物品重量超出背包剩余容量，则只能选择不放入背包。 */
        if(i == 0 || c == 0)
        {
            return 0 ;
        }
        if(wgt[i-1] > c){
            return knapsackDFS(wgt , val , i - 1 ,c);
        }
        int no = knapsackDFS(wgt , val , i - 1 ,c);
        int yes = knapsackDFS(wgt , val , i - 1 ,c - wgt[i-1]) + val[i-1];
        return std::max(no , yes) ;
    }


    // = ===========================================================

    //两数之和二 ，输入有序数组
    /*  输入：numbers = [2,7,11,15], target = 9
        输出：[1,2] 
        
        双指针问题：
        计算和 s = numbers[i] + numbers[j] , 对比s 与 target 
        因此存可概括为状态 s(i, j)
        */
    class Solution {
    public:
        std::vector<int> twoSum(std::vector<int>& numbers , int target)
        {
            int i = 0 , j = numbers.size() - 1 ; 
            while(i < j)
            {
                int s = numbers[i] + numbers[j] ; 
                if(s < target) i++ ;  // 行+1 
                else if (s > target)  j--  ; // 列-1
                else return{i+1 , j+1} ; // got
            }
            return {} ;
        }
    };


    //102. 二叉树的层序遍历（广度优先遍历，清晰图解）
    class TreeNode
    {
        public:
            int val ;
            TreeNode* left; 
            TreeNode* right ;

    };

    class Solution 
    {
        public:
        std::vector<std::vector<int>> levelOrder(TreeNode* root)
        {
            std::queue<TreeNode*> que;
            std::vector<std::vector<int>> res ;
            if(root != nullptr) que.push(root);  // que 率先填入根节点
            while(!que.empty())
            {
                std::vector<int> tmp ;
                //对于这个for循环，虽然在循环中对que添加了元素，
                //但后续迭代的i是基于最开始的i 

                //每个层级对应每一次循环的结束，下个层级新开一个循环
                for(int i = que.size(); i>0 ; i--){
                    root = que.front() ;
                    que.pop() ;
                    tmp.push_back(root->val) ;
                    if(root -> left != nullptr) que.push(root -> left) ; 
                    if(root -> right != nullptr)  que.push(root -> right) ;
                }   
                res.push_back(tmp) ;
            } 
            return res ;
        }
    };



    //二分法
    class Solution
    {
        public :
        int search (std::vector<int>& nums , int target)
        {
            int i = 0 , j = nums.size() -1 ; 
            while(i <= j)
            {
                int m = (i+j)/2;
                if(nums[m] < target) i = m+1;
                else if(nums[m] > target) j = m-1 ;
                else return m ;
            }
            return -1 ; 
        }
    };