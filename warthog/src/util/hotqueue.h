#ifndef WARTHOG_HOTQUEUE_H
#define WARTHOG_HOTQUEUE_H

// hotqueue.h
//
// A  Heap-On-Top (HOT) priority queue. Theory based on
// Boris V. Cherkassky and Andrew V. Goldberg 1996.
//
// @author: tnobes
// @created: 05/10/2022
//

#include "search_node.h"
#include "pqueue.h"

#include <cassert>
#include <iostream>
#include <vector>

namespace warthog
{

struct twolevel
{ static const uint32_t k_ = 2; };


class bucket
{
    public:
        bucket(unsigned int size, double fmax=0)
            : arr_(0), maxsize_(size), fmax_(fmax), fmin_(DBL_MAX), arrsize_(0)
        { resize(size); }

        ~bucket() { delete [] arr_; }

        void
        clear()
        {
            arrsize_ = 0;
            fmin_ = DBL_MAX;
        }

        void
        insert(warthog::search_node* val, double val_f)
        {
            if(!(val_f <= fmax_ ))
            {
                std::cerr << "err; bucket::insert node f_val outside bucket bounds. "
                        << "fmax = " << fmax_ << std::endl;
                exit(1);
            }

            if(arrsize_+1 > maxsize_)
            {
                resize(maxsize_*2);
            }
            arr_[arrsize_] = val;
            arrsize_++;
            if(val_f < fmin_) { fmin_ = val_f; }
        }

        inline void
        set_fmax(double val) { fmax_ = val; }

        double
        get_fmax() { return fmax_; }

        double
        get_fmin() { return fmin_; }

        uint32_t
        size() { return arrsize_; }

        uint32_t
        get_maxsize() { return maxsize_; }

        size_t
        mem()
        {
            return arrsize_*sizeof(warthog::search_node*)
                + sizeof(*this);
        }

        void
        print(std::ostream& out)
        {
            for(unsigned int i=0; i < arrsize_; i++)
            {
                arr_[i]->print(out);
                out << std::endl;
            }
        }

        warthog::search_node**
        get_arr()
        { return arr_; }

    private:
        warthog::search_node** arr_;
        unsigned int maxsize_;
        double fmax_;
        double fmin_;
        unsigned int arrsize_;


        // allocates more memory so the bucket can grow
        void
        resize(unsigned int newsize)
        {
            if(newsize < maxsize_)
            {
                std::cerr << "err; hotqueue::resize newsize < maxsize " << std::endl;
                exit(1);
            }
            warthog::search_node** tmp = new search_node*[newsize];
            for(unsigned int i=0; i < arrsize_; i++)
            {
                tmp[i] = arr_[i];
            }
            delete [] arr_;
            arr_ = tmp;
            maxsize_ = newsize;
        }
};

struct node
{
    warthog::bucket* b;
    node *next;
};

class circular_linked_list
{
    public:
        circular_linked_list()
        {
            head = NULL;
            tail = NULL;
            size = 0;
        }

        ~circular_linked_list()
        {
            this->clear();
        }

        void
        clear()
        {
            node *tmp = head->next;
            node *prev = NULL;
            while(tmp != head)
            {
                prev = tmp;
                tmp = tmp->next;
                delete tmp->b;
                delete prev;
            }
            delete tmp->b;
            delete tmp;
            head = NULL;
            tail = NULL;
        }

        void
        add_node(warthog::bucket* b)
        {
            node *tmp = new node;
            tmp->b = b;
            tmp->next = head;

            if(head == NULL)
            {
                head = tmp;
                head->next = head;
                tail = tmp;
            }
            else
            {
                tail->next = tmp;
                tail = tail->next;
            }
        }

        // moves HEAD to the first non-empty bucket.
        // HEAD set to NULL if all buckets are empty
        void
        rotate_empty()
        {
            node *tmp = head;
            while (tmp != NULL)
            {
                if(tmp->b->size()) { return; }
                tmp = tmp->next;
                head = tmp;
            }
        }

        void
        set_f_ranges(double w, double f)
        {
            node *tmp = head;
            if(tmp == tail)
            {
                tmp->b->set_fmax(DBL_MAX);
            }
            else
            {
                tmp->b->set_fmax(w * f + w);
            }
            tmp = tmp->next;

            double b_num = 2;
            while (tmp != head)
            {
                if(tmp == tail)
                {
                    tmp->b->set_fmax(DBL_MAX);
                }
                else
                {
                    tmp->b->set_fmax(w * f + b_num * w);
                }
                tmp = tmp->next;
                b_num++;
            }
        }

        void
        set_f_ranges(double f_opt)
        {
            node *tmp = head;
            if(tmp == tail)
            {
                tmp->b->set_fmax(DBL_MAX);
            }
            else
            {
                tmp->b->set_fmax(f_opt);
            }
            tmp = tmp->next;

            double b_num = 2;
            while (tmp != head)
            {
                if(tmp == tail)
                {
                    tmp->b->set_fmax(DBL_MAX);
                }
                else
                {
                    tmp->b->set_fmax(f_opt + b_num);
                }
                tmp = tmp->next;
                b_num++;
            }
        }

        void
        push(warthog::search_node* val, double w, double val_f)
        {
            node *tmp = head;
            if(val_f <= tmp->b->get_fmax())
            {
                tmp->b->insert(val, val_f);
            }
            tmp = tmp->next;
            while (tmp != head)
            {
                if(val_f <= tmp->b->get_fmax())
                {
                    tmp->b->insert(val, val_f);
                }
                tmp = tmp->next;
            }
        }

        void
        step_forward()
        {
            head = head->next;
            tail = tail->next;
        }

        node*
        get_head()
        { return head; }

        node*
        get_tail()
        { return tail; }

        void
        print(std::ostream& out)
        {
            node *tmp = head;
            tmp->b->print(out);
            tmp = tmp->next;
            while (tmp != head)
            {
                tmp->b->print(out);
                tmp = tmp->next;
            }
        }

        size_t
        mem()
        {
            size_t res = sizeof(*this);
            node *tmp = head;
            res += tmp->b->mem();
            tmp = tmp->next;
            while (tmp != head)
            {
                res += tmp->b->mem();
                tmp = tmp->next;
            }
            return res;
        }

    private:
        node *head;
        node *tail;
        size_t size;
};

template <class Comparator = warthog::cmp_less_search_node,
          class QType = warthog::min_q,
          class KLevelType = warthog::twolevel>
class hotqueue
{
	public:
        // k-level buckets with the top bucket being a heap
        hotqueue(double weight, Comparator* cmp, unsigned int size=1024)
            : hotqueue(weight, size)
        { cmp_ = cmp; }

        hotqueue(double weight=1, unsigned int size=1024)
            : k_(KLevelType().k_), weight_(weight), maxsize_(size), minqueue_(QType().is_min_),
            heap_ops_(0), totsize_(0), times_maintained_heap_(0), top_fmax_(0), f_opt_(0)
        {
            top_ = new warthog::pqueue<Comparator, QType>;
            populate_buckets(k_);
        }

        ~hotqueue() { }

        void
        populate_buckets(uint32_t k)
        {
            for(unsigned int i=0; i < k-1; i++)
            {
                buckets_.add_node(new warthog::bucket(maxsize_));
            }
        }

        // removes all elements from the hotqueue
        void
        clear()
        {
            top_->clear();
            buckets_.clear();
            this->populate_buckets(k_);
            heap_ops_ = 0;
            totsize_ = 0;
            times_maintained_heap_ = 0;
            top_fmax_ = 0;
            if(f_opt_) { buckets_.set_f_ranges(f_opt_); }
        }

        // insert a new element into the hotqueue
        void
        push(warthog::search_node* val)
        {
            double val_f = val->get_f();
            // if this is the start node, set w*fmin
            // if this is the start node, set f-cutoff
            if(!top_fmax_)
            {
                top_fmax_ = weight_ * val_f;
                if(f_opt_)
                {
                    top_fmax_ = f_opt_;
                    buckets_.set_f_ranges(f_opt_);
                }
                else
                {
                    top_fmax_ = weight_ * val_f;
                    buckets_.set_f_ranges(weight_, val_f);
                }
            }

            // belongs in top (min-heap)
            if(val_f <= top_fmax_)
            {
                // ignore the node if it is already expanded
                // (have already expanded a relaxed version)
                if(!val->get_expanded())
                {
                    unsigned int heapsize_diff = top_->size();
                    top_->push(val);
                    heapsize_diff = top_->size() - heapsize_diff;
                    totsize_ += heapsize_diff;
                }
            }
            // belongs in a lower bucket (unsorted array)
            else
            {
                // set priority to inf if the node has been generated,
                // but not yet on open.
                totsize_++;
                val->set_priority(warthog::INF32);
                buckets_.push(val, weight_, val_f);
            }
        }

        // remove the top element from the pqueue
        warthog::search_node*
        pop()
        {
            totsize_--;
            return top_->pop();
        }

        // @return true if heap contains search node @param n
		// and return false if it does not
		inline bool
		contains(warthog::search_node* n)
		{ return top_->contains(n); }

        // retrieve the top element without removing it
		inline warthog::search_node*
		peek()
		{ return top_->peek(); }

        // reprioritise the specified element (up or down)
        void
        decrease_key(warthog::search_node* val)
        {
            if(val->get_priority() < top_->size())
            {
                top_->decrease_key(val);
            }
            else
            {
                this->push(val);
            }
        }

        void
        increase_key(warthog::search_node* val)
        { top_->increase_key(val); }

        // assumes we have stepped forward so
        // that we want to empty tail
        void
        empty_tail()
        {
            // save the array and the size
            warthog::search_node** arr = buckets_.get_tail()->b->get_arr();
            unsigned int arrsize = buckets_.get_tail()->b->size();
            // clear the bucket ahead of re-pushing search nodes
            buckets_.get_tail()->b->clear();
            totsize_ -= arrsize;
            for(unsigned int i=0; i < arrsize; i++)
            {
                // node has not been removed from the bucket
                if(arr[i] != 0)
                {
                    this->push(arr[i]);
                }
            }
        }

        // when the top heap is empty, shift buckets upwards
        // and heapify the new top bucket
        inline void
        maintain_heap()
        {
            // if the top heap is empty,
            // populate from non-empty bucket
            if(!top_->size() && totsize_)
            {
                // move HEAD to first non-empty bucket
                buckets_.rotate_empty();
                if(!buckets_.get_head()) {return; }
                // push first non-empty bucket into top heap
                times_maintained_heap_++;
                // store the bucket fmin and recalculate heap fmax
                double b_fmin = buckets_.get_head()->b->get_fmin();
                top_fmax_ = weight_ * b_fmin;
                // move head and tail forward to be next 'first' bucket
                buckets_.step_forward();
                // redefine the fmax ranges
                buckets_.set_f_ranges(weight_, b_fmin);
                // empty all elements from bucket (now tail) into
                // respective heap or buckets based on new cutoffs
                uint32_t prev_heap_ops = top_->get_heap_ops();
                this->empty_tail();
                heap_ops_ += top_->get_heap_ops() - prev_heap_ops;
                // NB: relaxed nodes already expanded are not pushed to top.
                // this means that top may be empty after emptying the tail
                // in the case the only val.f = fmin is ignored.
                // In this case, we must maintian the heap again with the new fmin.
                if(!top_-size()) { maintain_heap(); }
            }
        }

        uint32_t
        get_heap_ops()
        { return top_->get_heap_ops(); }
        // { return heap_ops_ + top_->get_heap_ops(); }

        uint32_t
        get_heap_maint()
        { return times_maintained_heap_; }

        inline uint32_t
		num_buckets()
		{ return k_; }

        inline uint32_t
		size()
		{ return totsize_; }

        inline bool
		is_minqueue()
		{ return top_->is_minqueue(); }

        inline void
        set_f_opt(double f_opt)
        {
            f_opt_ = f_opt;
            // update the fmax ranges
            buckets_.set_f_ranges(f_opt);
        }

        // @return the weight of the hotqueue
        inline double
        get_f_opt()
        { return f_opt_; }

        void
        print(std::ostream& out)
        {
            top_->print(out);
            buckets_.print(out);
        }

        size_t
		mem()
		{
			return top_->mem()
				+ sizeof(*this)
                + buckets_.mem();
		}

	private:
        uint32_t k_;
        double weight_;
        unsigned int maxsize_;
        bool minqueue_;
        uint32_t heap_ops_;
        uint32_t totsize_;
        warthog::pqueue_min* top_;
        warthog::circular_linked_list buckets_;
        Comparator* cmp_;
        uint32_t times_maintained_heap_;
        double top_fmax_;
        double f_opt_; // optimal cost of the query
};

typedef hotqueue<warthog::cmp_less_search_node, warthog::min_q, warthog::twolevel> hotqueue_min;
typedef hotqueue<warthog::cmp_greater_search_node, warthog::max_q, warthog::twolevel> hotqueue_max;

}

#endif

